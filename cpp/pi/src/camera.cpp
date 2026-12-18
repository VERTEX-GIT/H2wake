#include "camera.hpp"

#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <limits>
#include <poll.h>
#include <stdexcept>
#include <sys/wait.h>
#include <unistd.h>

#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include "affinity.hpp"
#include "log.hpp"

namespace h2wake {
namespace {

double monotonic() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

class UsbSource : public FrameSource {
public:
    UsbSource(int index, int w, int h) {
#if defined(__linux__)
        cap_.open(index, cv::CAP_V4L2);
#else
        cap_.open(index);
#endif
        if (!cap_.isOpened())
            throw std::runtime_error("USB 카메라 " + std::to_string(index) + "을(를) 열 수 없습니다. 연결/번호를 확인하세요.");
        cap_.set(cv::CAP_PROP_FRAME_WIDTH, w);
        cap_.set(cv::CAP_PROP_FRAME_HEIGHT, h);
        cap_.set(cv::CAP_PROP_BUFFERSIZE, 1);
    }
    bool read(cv::Mat& bgr) override { return cap_.read(bgr) && !bgr.empty(); }

private:
    cv::VideoCapture cap_;
};

// rpicam-vid writes raw I420 frames to stdout; we read them from a pipe.
class CsiSource : public FrameSource {
public:
    CsiSource(int w, int h) : yuv_(h * 3 / 2, w, CV_8UC1) {
        int fds[2];
        if (::pipe(fds) != 0) throw std::runtime_error("pipe failed");
        pid_ = ::fork();
        if (pid_ == 0) {
            ::dup2(fds[1], STDOUT_FILENO);
            ::close(fds[0]);
            ::close(fds[1]);
            std::string ws = std::to_string(w), hs = std::to_string(h);
            for (const char* prog : {"rpicam-vid", "libcamera-vid"})
                ::execlp(prog, prog, "-t", "0", "-n", "--codec", "yuv420", "--width", ws.c_str(),
                         "--height", hs.c_str(), "--framerate", "30", "--flush", "-o", "-",
                         static_cast<char*>(nullptr));
            _exit(127);
        }
        ::close(fds[1]);
        fd_ = fds[0];
        if (pid_ < 0) throw std::runtime_error("fork failed");
    }
    ~CsiSource() override {
        if (fd_ >= 0) ::close(fd_);
        if (pid_ > 0) {
            ::kill(pid_, SIGTERM);
            for (int i = 0; i < 50 && ::waitpid(pid_, nullptr, WNOHANG) == 0; ++i) ::usleep(20000);
            ::kill(pid_, SIGKILL);
            ::waitpid(pid_, nullptr, 0);
        }
    }
    bool read(cv::Mat& bgr) override {
        size_t need = yuv_.total(), got = 0;
        while (got < need) {
            pollfd p{fd_, POLLIN, 0};
            if (::poll(&p, 1, 2000) <= 0) return false;  // no data for 2 s
            ssize_t n = ::read(fd_, yuv_.data + got, need - got);
            if (n <= 0) {
                if (n < 0 && errno == EINTR) continue;
                return false;  // rpicam-vid exited
            }
            got += static_cast<size_t>(n);
        }
        cv::cvtColor(yuv_, bgr, cv::COLOR_YUV2BGR_I420);
        return true;
    }

private:
    cv::Mat yuv_;
    int fd_ = -1;
    pid_t pid_ = -1;
};

}  // namespace

bool csi_camera_present() {
#if defined(__linux__)
    FILE* p = ::popen("rpicam-hello --list-cameras 2>/dev/null || libcamera-hello --list-cameras 2>/dev/null", "r");
    if (!p) return false;
    char line[256];
    bool found = false;
    while (std::fgets(line, sizeof line, p))
        if (std::strstr(line, "Available cameras")) found = true;
    ::pclose(p);
    return found;
#else
    return false;
#endif
}

std::unique_ptr<FrameSource> open_source(const std::string& selection, int w, int h) {
    if (selection == "csi" || (selection == "auto" && csi_camera_present())) {
        if (selection == "csi" && !csi_camera_present())
            throw std::runtime_error("CSI 카메라가 감지되지 않았습니다. 케이블 방향과 연결을 확인하세요.");
        return std::make_unique<CsiSource>(w, h);
    }
    int index = selection == "auto" ? 0 : std::stoi(selection);
    return std::make_unique<UsbSource>(index, w, h);
}

CameraStream::CameraStream(std::string selection, int width, int height, SourceOpener opener,
                           std::vector<int> cores, std::vector<double> backoff)
    : selection_(std::move(selection)), width_(width), height_(height), opener_(std::move(opener)),
      cores_(std::move(cores)), backoff_(std::move(backoff)) {}

CameraStream::~CameraStream() { stop(); }

void CameraStream::start() { thread_ = std::thread(&CameraStream::run, this); }

void CameraStream::stop() {
    {
        std::lock_guard<std::mutex> lock(mu_);
        stopping_ = true;
    }
    cv_.notify_all();
    if (thread_.joinable()) thread_.join();
}

void CameraStream::set_error(const std::string& message) {
    std::lock_guard<std::mutex> lock(mu_);
    if (message != error_) LOG_E("h2wake.camera", "Camera: %s", message.c_str());
    error_ = message;
}

void CameraStream::run() {
    pin_current_thread(cores_, "h2w-capture");
    std::unique_ptr<FrameSource> source;
    size_t attempts = 0;
    int fails = 0;
    cv::Mat frame;
    auto stopping = [&] {
        std::lock_guard<std::mutex> lock(mu_);
        return stopping_;
    };
    auto sleep_for = [&](double s) {
        std::unique_lock<std::mutex> lock(mu_);
        cv_.wait_for(lock, std::chrono::duration<double>(s), [&] { return stopping_; });
    };
    while (!stopping()) {
        if (!source) {
            try {
                source = opener_(selection_, width_, height_);
            } catch (const std::exception& e) {
                set_error(std::string("open failed: ") + e.what());
                sleep_for(backoff_[std::min(attempts, backoff_.size() - 1)]);
                ++attempts;
                continue;
            }
            {
                std::lock_guard<std::mutex> lock(mu_);
                if (attempts || seq_) ++reopens_;
                error_.clear();
            }
            LOG_I("h2wake.camera", "Camera opened (%s)", selection_.c_str());
            attempts = 0;
            fails = 0;
        }
        bool ok = false;
        try {
            ok = source->read(frame);
        } catch (const std::exception& e) {
            set_error(std::string("read error: ") + e.what());
        }
        if (!ok) {
            if (++fails >= kFailsBeforeReopen) {
                set_error(std::to_string(fails) + " failed reads, reopening");
                source.reset();
            } else {
                sleep_for(0.05);
            }
            continue;
        }
        fails = 0;
        const double received = monotonic();
        {
            std::lock_guard<std::mutex> lock(mu_);
            std::swap(latest_, frame);  // no copy: buffers rotate
            ++seq_;
            frame_time_ = received;
        }
        cv_.notify_all();
    }
}

bool CameraStream::wait_frame(uint64_t after, double timeout, cv::Mat* out, uint64_t* seq, double* received) {
    std::unique_lock<std::mutex> lock(mu_);
    cv_.wait_for(lock, std::chrono::duration<double>(timeout), [&] { return seq_ > after || stopping_; });
    if (seq_ <= after) return false;
    latest_.copyTo(*out);
    *seq = seq_;
    if (received) *received = frame_time_;
    return true;
}

double CameraStream::age() const {
    std::lock_guard<std::mutex> lock(mu_);
    return frame_time_ < 0 ? std::numeric_limits<double>::infinity() : monotonic() - frame_time_;
}

std::string CameraStream::error() const {
    std::lock_guard<std::mutex> lock(mu_);
    return error_;
}

int CameraStream::reopens() const {
    std::lock_guard<std::mutex> lock(mu_);
    return reopens_;
}

}  // namespace h2wake
