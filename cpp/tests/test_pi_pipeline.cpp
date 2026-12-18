// Camera thread, inference thread and control logic with fakes.
#include <atomic>
#include <chrono>
#include <thread>

#include "camera.hpp"
#include "check.hpp"
#include "inference.hpp"
#include "monitor.hpp"

using namespace h2wake;
using namespace std::chrono_literals;

namespace {

class ScriptSource : public FrameSource {
public:
    ScriptSource(std::vector<bool> script, std::atomic<bool>* released)
        : script_(std::move(script)), released_(released) {}
    ~ScriptSource() override {
        if (released_) *released_ = true;
    }
    bool read(cv::Mat& bgr) override {
        std::this_thread::sleep_for(2ms);
        bool ok = script_.empty() ? true : script_.front();
        if (!script_.empty()) script_.erase(script_.begin());
        if (ok) bgr = cv::Mat(480, 640, CV_8UC3, cv::Scalar(10, 20, 30));
        return ok;
    }

private:
    std::vector<bool> script_;
    std::atomic<bool>* released_;
};

}  // namespace

TEST(camera_open_retry_then_frames) {
    std::atomic<int> fails{3};
    CameraStream cam("0", 640, 480,
                     [&](const std::string&, int, int) -> std::unique_ptr<FrameSource> {
                         if (fails-- > 0) throw std::runtime_error("camera 0 cannot be opened");
                         return std::make_unique<ScriptSource>(std::vector<bool>{}, nullptr);
                     },
                     {}, {0.01});
    cam.start();
    cv::Mat f;
    uint64_t seq = 0;
    CHECK(cam.wait_frame(0, 2.0, &f, &seq));
    CHECK(seq > 0);
    CHECK_EQ(f.cols, 640);
    CHECK(cam.error().empty());
    cam.stop();
}

TEST(camera_read_failures_reopen) {
    std::atomic<int> opens{0};
    std::atomic<bool> released{false};
    CameraStream cam("0", 640, 480,
                     [&](const std::string&, int, int) -> std::unique_ptr<FrameSource> {
                         if (opens++ == 0)
                             return std::make_unique<ScriptSource>(
                                 std::vector<bool>{true, false, false, false, false, false, false}, &released);
                         return std::make_unique<ScriptSource>(std::vector<bool>{}, nullptr);
                     },
                     {}, {0.01});
    cam.start();
    auto deadline = std::chrono::steady_clock::now() + 3s;
    while (opens < 2 && std::chrono::steady_clock::now() < deadline) std::this_thread::sleep_for(5ms);
    CHECK_EQ(opens.load(), 2);
    CHECK(released.load());
    cv::Mat f;
    uint64_t seq;
    CHECK(cam.wait_frame(1, 2.0, &f, &seq));
    CHECK(cam.reopens() >= 1);
    cam.stop();
}

TEST(camera_stall_does_not_block_reader) {
    std::atomic<bool> release{false};
    class Stuck : public FrameSource {
    public:
        explicit Stuck(std::atomic<bool>* r) : r_(r) {}
        bool read(cv::Mat&) override {
            while (!*r_) std::this_thread::sleep_for(5ms);
            return false;
        }
        std::atomic<bool>* r_;
    };
    CameraStream cam("0", 640, 480,
                     [&](const std::string&, int, int) { return std::make_unique<Stuck>(&release); });
    cam.start();
    auto t0 = std::chrono::steady_clock::now();
    cv::Mat f;
    uint64_t seq;
    CHECK(!cam.wait_frame(0, 0.2, &f, &seq));
    CHECK(std::chrono::steady_clock::now() - t0 < 1s);
    CHECK(std::isinf(cam.age()));
    release = true;
    cam.stop();
}

// ---- inference worker -----------------------------------------------------------
namespace {
class FakeLandmarker : public Landmarker {
public:
    explicit FakeLandmarker(std::atomic<int>* mode) : mode_(mode) {}
    FaceResult process(const cv::Mat&) override {
        int m = *mode_;
        if (m == 1) throw std::runtime_error("ORT failure");
        if (m == 2) std::this_thread::sleep_for(600ms);
        FaceResult r;
        r.face = true;
        r.landmarks.assign(478, {0.5f, 0.5f});
        return r;
    }
    void reset_tracking() override {}
    std::atomic<int>* mode_;
};

CameraStream* make_camera() {
    auto* cam = new CameraStream("0", 640, 480, [](const std::string&, int, int) {
        return std::make_unique<ScriptSource>(std::vector<bool>{}, nullptr);
    });
    cam->start();
    return cam;
}
}  // namespace

TEST(inference_outputs_mirrored_frames) {
    std::unique_ptr<CameraStream> cam(make_camera());
    std::atomic<int> mode{0};
    InferenceWorker w(*cam, [&] { return std::make_unique<FakeLandmarker>(&mode); }, 640, 480);
    w.start();
    InferenceOutput out;
    CHECK(w.wait_output(0, 2.0, &out));
    CHECK(out.ok);
    CHECK(out.result.face);
    CHECK_EQ(out.frame.cols, 640);
    CHECK(w.ready());
    w.stop();
    cam->stop();
}

TEST(inference_error_reloads_with_backoff) {
    std::unique_ptr<CameraStream> cam(make_camera());
    std::atomic<int> mode{1};
    std::atomic<int> loads{0};
    InferenceWorker w(*cam, [&] { ++loads; return std::make_unique<FakeLandmarker>(&mode); }, 640, 480,
                      {}, {0.05});
    w.start();
    InferenceOutput out;
    CHECK(w.wait_output(0, 2.0, &out));
    CHECK(!out.ok);
    CHECK(out.error.find("ORT failure") != std::string::npos);
    mode = 0;
    uint64_t seq = out.seq;
    bool recovered = false;
    for (int i = 0; i < 40 && !recovered; ++i)
        if (w.wait_output(seq, 0.1, &out)) {
            seq = out.seq;
            recovered = out.ok;
        }
    CHECK(recovered);
    CHECK(loads >= 2);
    CHECK(w.restarts() >= 1);
    w.stop();
    cam->stop();
}

TEST(inference_load_failure_reported) {
    std::unique_ptr<CameraStream> cam(make_camera());
    InferenceWorker w(*cam, []() -> std::unique_ptr<Landmarker> { throw std::runtime_error("model missing"); },
                      640, 480, {}, {0.05});
    w.start();
    std::this_thread::sleep_for(100ms);
    CHECK(!w.ready());
    CHECK(w.error().find("model missing") != std::string::npos);
    w.stop();
    cam->stop();
}

TEST(inference_busy_for_detects_stall) {
    std::unique_ptr<CameraStream> cam(make_camera());
    std::atomic<int> mode{2};
    InferenceWorker w(*cam, [&] { return std::make_unique<FakeLandmarker>(&mode); }, 640, 480);
    w.start();
    std::this_thread::sleep_for(400ms);
    CHECK(w.busy_for() > 0.1);
    mode = 0;
    w.stop();
    cam->stop();
}

// ---- monitor (control logic) ----------------------------------------------------
namespace {
struct FakePico : PicoOut {
    struct Sent {
        char code;
        bool face;
        double x, y;
        uint32_t count;
    };
    std::vector<Sent> sent;
    void send_state(char code, bool face, double x, double y, uint32_t count, bool) override {
        sent.push_back({code, face, x, y, count});
    }
    void poll() override {}
    char last() const { return sent.empty() ? 0 : sent.back().code; }
};

InferenceOutput face_output(float opening) {
    InferenceOutput o;
    o.ok = true;
    o.frame = cv::Mat(480, 640, CV_8UC3, cv::Scalar::all(0));
    o.result.face = true;
    o.result.landmarks.assign(478, {0.5f, 0.5f});
    for (int i = 0; i < 478; ++i) o.result.landmarks[i] = {0.4f + (i % 10) * 0.02f, 0.3f + (i / 50) * 0.04f};
    for (auto [idx, cx] : {std::pair{&kLeftEye, 0.6f}, std::pair{&kRightEye, 0.4f}}) {
        auto& e = *idx;
        auto& lm = o.result.landmarks;
        lm[e[0]] = {cx - 0.05f, 0.4f};
        lm[e[3]] = {cx + 0.05f, 0.4f};
        lm[e[1]] = {cx - 0.02f, 0.4f - opening};
        lm[e[2]] = {cx + 0.02f, 0.4f - opening};
        lm[e[5]] = {cx - 0.02f, 0.4f + opening};
        lm[e[4]] = {cx + 0.02f, 0.4f + opening};
    }
    return o;
}

Settings test_settings() {
    Settings s;
    s.drowsy_time = 1.0;
    return s;
}
}  // namespace

TEST(monitor_drowsy_sends_d_and_counts) {
    FakePico pico;
    Monitor m(test_settings(), &pico);
    for (int i = 0; i < 15; ++i) m.on_output(face_output(0.002f), i * 0.1);
    CHECK(m.warning_active());
    CHECK_EQ(pico.last(), 'D');
    CHECK_EQ(pico.sent.back().count, 1u);  // counted before the first D goes out
    CHECK(pico.sent.back().face);
    m.on_output(face_output(0.03f), 1.6);
    CHECK(!m.warning_active());
    CHECK_EQ(pico.last(), 'A');
    CHECK_EQ(pico.sent.back().count, 1u);
    CHECK_EQ(m.drowsy_events(), 1);
}

TEST(monitor_tracking_sign_matches_python) {
    FakePico pico;
    Monitor m(test_settings(), &pico);
    auto o = face_output(0.03f);
    for (auto& p : o.result.landmarks) p.x = p.x * 0.3f;  // face on the left of the mirrored image
    m.on_output(o, 0);
    CHECK(!pico.sent.empty());
    CHECK(pico.sent.back().x > 0);  // unmirrored: face is on the camera's right
}

TEST(monitor_inference_error_forces_safe_state) {
    FakePico pico;
    Monitor m(test_settings(), &pico);
    for (int i = 0; i < 15; ++i) m.on_output(face_output(0.002f), i * 0.1);
    CHECK_EQ(pico.last(), 'D');
    InferenceOutput bad;
    bad.ok = false;
    bad.error = "ORT failure";
    auto v = m.on_output(bad, 1.6);
    CHECK(v.status == Status::AiError);
    CHECK(!m.warning_active());
    CHECK_EQ(pico.last(), 'N');  // fan off on the Pico
    CHECK(!pico.sent.back().face);
    m.on_output(face_output(0.03f), 1.7);
    CHECK(m.safe_reason().empty());
}

TEST(monitor_idle_camera_and_stall) {
    FakePico pico;
    Monitor m(test_settings(), &pico);
    auto v = m.on_idle(0, 5.0, "unplugged", 0, true, "");
    CHECK(v.status == Status::NoCamera);
    CHECK(m.safe_reason().find("camera") != std::string::npos);
    CHECK_EQ(pico.last(), 'N');
    v = m.on_idle(0, 0.1, "", 4.0, true, "");
    CHECK(v.status == Status::AiError);
    CHECK(m.safe_reason().find("stalled") != std::string::npos);
    v = m.on_idle(0, 0.1, "", 0, false, "model missing");
    CHECK(v.status == Status::AiError);
}

TEST(monitor_no_face_and_stop) {
    FakePico pico;
    Monitor m(test_settings(), &pico);
    InferenceOutput o;
    o.ok = true;
    o.frame = cv::Mat(480, 640, CV_8UC3);
    auto v = m.on_output(o, 0);
    CHECK(v.status == Status::NoFace);
    CHECK_EQ(pico.last(), 'N');
    m.stop();
    CHECK_EQ(pico.last(), 'S');
}

TEST(monitor_state_codes) {
    CHECK_EQ(state_code(Status::InvalidEar), 'I');
    CHECK_EQ(state_code(Status::OneEyeClosed), 'O');
    CHECK_EQ(state_code(Status::EyesClosed), 'C');
    CHECK_EQ(state_code(Status::Awake), 'A');
    CHECK_EQ(state_code(Status::Drowsy), 'D');
    CHECK_EQ(state_code(Status::NoCamera), 'N');
    CHECK_EQ(state_code(Status::AiError), 'N');
}

TEST(monitor_rejects_stale_and_repeated_frames) {
    FakePico pico;
    Monitor monitor(test_settings(), &pico);
    auto out = face_output(.002f);
    out.received = 1;
    CHECK(monitor.on_output(out, 1.4).status == Status::AiError);
    CHECK_EQ(pico.last(), 'N');
    out.received = 2;
    CHECK(monitor.on_output(out, 2.1).status == Status::EyesClosed);
    CHECK(monitor.on_output(out, 2.2).status == Status::AiError);
    CHECK_EQ(pico.last(), 'N');
}

TEST(monitor_does_not_recount_after_one_missing_frame) {
    FakePico pico;
    Monitor monitor(test_settings(), &pico);
    auto out = face_output(.002f);
    for (int i = 0; i < 36; ++i) {
        out.result.face = i != 16;
        monitor.on_output(out, i / 10.);
        if (i == 16) CHECK_EQ(pico.last(), 'N');
    }
    CHECK_EQ(pico.last(), 'D');
    CHECK_EQ(monitor.drowsy_events(), 1);
}
