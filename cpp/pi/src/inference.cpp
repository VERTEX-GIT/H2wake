#include "inference.hpp"

#include <chrono>

#include <opencv2/imgproc.hpp>

#include "affinity.hpp"
#include "log.hpp"

namespace h2wake {

static double monotonic() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

InferenceWorker::InferenceWorker(CameraStream& camera, LandmarkerFactory factory, int width,
                                 int height, std::vector<int> cores, std::vector<double> backoff)
    : camera_(camera), factory_(std::move(factory)), width_(width), height_(height),
      cores_(std::move(cores)), backoff_(std::move(backoff)) {}

InferenceWorker::~InferenceWorker() { stop(); }

void InferenceWorker::start() { thread_ = std::thread(&InferenceWorker::run, this); }

void InferenceWorker::stop() {
    stopping_ = true;
    cv_.notify_all();
    if (thread_.joinable()) thread_.join();
}

void InferenceWorker::run() {
    // Pin first: ONNX Runtime's worker threads, created below, inherit the mask.
    pin_current_thread(cores_, "h2w-inference");
    std::unique_ptr<Landmarker> landmarker;
    size_t failures = 0;
    double next_load = 0;
    uint64_t camera_seq = 0;
    cv::Mat raw, mirrored;
    while (!stopping_) {
        if (!landmarker) {
            if (monotonic() < next_load) {
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
                continue;
            }
            double t0 = monotonic();
            try {
                landmarker = factory_();
                LOG_I("h2wake.inference", "Face Landmarker ready in %.1fs", monotonic() - t0);
                ready_ = true;
                if (failures) {
                    std::lock_guard<std::mutex> lock(mu_);
                    ++restarts_;
                }
            } catch (const std::exception& e) {
                double delay = backoff_[std::min(failures, backoff_.size() - 1)];
                ++failures;
                next_load = monotonic() + delay;
                LOG_E("h2wake.inference", "Face Landmarker load failed: %s (retry in %.0fs)", e.what(), delay);
                std::lock_guard<std::mutex> lock(mu_);
                error_ = e.what();
                continue;
            }
        }
        InferenceOutput out;
        if (!camera_.wait_frame(camera_seq, 0.25, &raw, &camera_seq, &out.received)) continue;
        cv::flip(raw, mirrored, 1);
        if (mirrored.cols != width_ || mirrored.rows != height_)
            cv::resize(mirrored, out.frame, cv::Size(width_, height_));
        else
            mirrored.copyTo(out.frame);

        double t0 = monotonic();
        busy_since_ = t0;
        try {
            out.result = landmarker->process(out.frame);
            out.ok = true;
            failures = 0;
        } catch (const std::exception& e) {
            out.error = e.what();
            LOG_E("h2wake.inference", "Inference failure: %s (reloading)", e.what());
            landmarker.reset();
            ready_ = false;
            next_load = monotonic() + backoff_[std::min(failures, backoff_.size() - 1)];
            ++failures;
        }
        busy_since_ = -1;
        out.ms = (monotonic() - t0) * 1000;
        {
            std::lock_guard<std::mutex> lock(mu_);
            out.seq = latest_.seq + 1;
            if (out.ok) {
                total_ms_ += out.ms;
                ++frames_;
                error_.clear();
            } else {
                error_ = out.error;
            }
            latest_ = std::move(out);
        }
        cv_.notify_all();
    }
}

bool InferenceWorker::wait_output(uint64_t after, double timeout, InferenceOutput* out) {
    std::unique_lock<std::mutex> lock(mu_);
    cv_.wait_for(lock, std::chrono::duration<double>(timeout),
                 [&] { return latest_.seq > after || stopping_; });
    if (latest_.seq <= after) return false;
    out->seq = latest_.seq;
    out->received = latest_.received;
    out->ok = latest_.ok;
    out->error = latest_.error;
    out->ms = latest_.ms;
    out->result = latest_.result;
    latest_.frame.copyTo(out->frame);
    return true;
}

double InferenceWorker::busy_for() const {
    double since = busy_since_;
    return since < 0 ? 0 : monotonic() - since;
}

bool InferenceWorker::ready() const { return ready_; }

std::string InferenceWorker::error() const {
    std::lock_guard<std::mutex> lock(mu_);
    return error_;
}

int InferenceWorker::restarts() const {
    std::lock_guard<std::mutex> lock(mu_);
    return restarts_;
}

double InferenceWorker::take_average_ms() {
    std::lock_guard<std::mutex> lock(mu_);
    double avg = frames_ ? total_ms_ / frames_ : 0;
    total_ms_ = 0;
    frames_ = 0;
    return avg;
}

}  // namespace h2wake
