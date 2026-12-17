// Closed-loop simulation of the whole system with real images and the real
// models: a virtual pan/tilt camera looks at a large "world" picture; each
// 70 ms its view is cropped from the servo angles, mirrored and run through
// FaceMesh -> Monitor -> PicoLink -> UART bytes -> Pico firmware core, and the
// firmware's servo angles move the view.  Checks that the camera ends up
// centered on the face and that closed eyes turn the fan on (and off again).
//
// Camera model (direction = +1): pan angle up -> view moves right in the
// world, tilt angle up -> view moves down.  That is the convention in which
// main's README says the default direction is correct; if a real mount is
// the other way round, `set pan direction -1` flips it.
#include <cmath>
#include <cstring>
#include <string>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "../pico/test_support/fake_hal.hpp"
#include "check.hpp"
#include "core.hpp"
#include "face_mesh.hpp"
#include "monitor.hpp"
#include "pico_link.hpp"

using namespace h2wake;
using h2wake::pico::Firmware;
using h2wake::pico::kFanActiveLevel;
using h2wake::pico::testing::FakeHal;
using h2wake::pico::testing::run_loop;

namespace {

constexpr int kW = 640, kH = 480;
constexpr int kWorldW = 1920, kWorldH = 1440;
constexpr double kPxPerDeg = 12.0;
const cv::Point kImageAt(880, 775);  // where the 640x480 photo sits in the world

class Wire : public SerialPort {
public:
    explicit Wire(FakeHal* hal) : hal_(hal) {}
    long write(const char* d, size_t n) override {
        hal_->uart_rx.insert(hal_->uart_rx.end(), d, d + n);
        return long(n);
    }
    long read(char* buf, size_t cap) override {
        size_t n = std::min(cap, hal_->uart_tx.size());
        std::memcpy(buf, hal_->uart_tx.data(), n);
        hal_->uart_tx.erase(0, n);
        return long(n);
    }
    std::string last_error() const override { return ""; }

private:
    FakeHal* hal_;
};

cv::Mat world_with(const std::string& photo) {
    cv::Mat world(kWorldH, kWorldW, CV_8UC3, cv::Scalar(120, 120, 120));
    cv::Mat img = cv::imread(std::string(H2WAKE_SOURCE_DIR) + "/tests/data/" + photo);
    if (img.empty()) return cv::Mat();
    img.copyTo(world(cv::Rect(kImageAt, img.size())));
    return world;
}

struct Sim {
    FakeHal hal;
    Firmware fw{hal};
    PicoLink link{"/dev/serial0",
                  [this](const std::string&, std::string*) -> std::unique_ptr<SerialPort> {
                      return std::make_unique<Wire>(&hal);
                  },
                  [this] { return hal.now_ms() / 1000.0; }};
    struct Out : PicoOut {
        PicoLink* l;
        void send_state(char c, bool f, double x, double y, uint32_t n, bool force) override {
            l->send_state(c, f, x, y, n, force);
        }
        void poll() override { l->poll(); }
    } out;
    Settings settings;
    Monitor monitor{settings, &out};
    FaceMeshOptions opt;
    FaceMesh mesh;
    cv::Mat world;
    View last;
    double last_x = NAN, last_y = NAN;

    static FaceMeshOptions options() {
        FaceMeshOptions o;
        o.model_dir = std::string(H2WAKE_SOURCE_DIR) + "/models";
        o.threads = 2;
        return o;
    }
    Sim() : mesh(options()) {
        out.l = &link;
        fw.start();  // boot delay + servos attach at center
    }
    bool fan() const { return hal.fan_pin == kFanActiveLevel; }
    double pan() { return fw.controller().pan.angle; }
    double tilt() { return fw.controller().tilt.angle; }

    // One camera frame: crop the view, mirror it as the app does, infer, control.
    void frame() {
        int cx = int(std::lround(kWorldW / 2 + kPxPerDeg * (pan() - 90)));
        int cy = int(std::lround(kWorldH / 2 + kPxPerDeg * (tilt() - 90)));
        cv::Mat view = world(cv::Rect(cx - kW / 2, cy - kH / 2, kW, kH));
        InferenceOutput o;
        cv::flip(view, o.frame, 1);
        o.result = mesh.process(o.frame);
        o.ok = true;
        last = monitor.on_output(o, hal.now_ms() / 1000.0);
        if (last.face) {
            last_x = 1.0 - double(last.box.x * 2 + last.box.width) / kW;
            last_y = double(last.box.y * 2 + last.box.height) / kH - 1.0;
        }
        run_loop(fw, hal, 70);
    }
    void run(double seconds) {
        for (int i = 0; i < int(seconds / 0.07); ++i) frame();
    }
};

}  // namespace

TEST(e2e_sim_camera_follows_face_and_closed_eyes_turn_fan_on) {
    Sim sim;
    sim.world = world_with("astronaut_640.png");
    cv::Mat closed = world_with("astronaut_closed.png");
    CHECK(!sim.world.empty() && !closed.empty());
    if (sim.world.empty() || closed.empty()) return;

    // 1) Face starts off-center (right and below); the camera must follow.
    sim.frame();
    CHECK(sim.last.face);
    double x0 = sim.last_x, y0 = sim.last_y;
    std::printf("    start: face offset x=%+.2f y=%+.2f  pan=%.1f tilt=%.1f\n", x0, y0, sim.pan(), sim.tilt());
    CHECK(x0 > 0.3 && y0 > 0.3);
    sim.run(8.0);
    std::printf("    after 8 s: face offset x=%+.2f y=%+.2f  pan=%.1f tilt=%.1f\n", sim.last_x, sim.last_y,
                sim.pan(), sim.tilt());
    CHECK(sim.last.face);
    CHECK(std::fabs(sim.last_x) < 0.15);  // inside / near the 9 % dead zone
    CHECK(std::fabs(sim.last_y) < 0.15);
    CHECK(sim.pan() > 100 && sim.tilt() > 98);
    CHECK(sim.last.status == Status::Awake);
    CHECK(!sim.fan());

    // 2) Eyes close: EYES CLOSED first, fan ON only after drowsy_time (1.5 s).
    std::swap(sim.world, closed);
    sim.run(0.7);
    CHECK(sim.last.status == Status::EyesClosed);
    CHECK(!sim.fan());
    int frames = 0;
    while (!sim.fan() && frames < 60) {
        sim.frame();
        ++frames;
    }
    double t_on = 0.7 + frames * 0.07;
    std::printf("    eyes closed: fan ON after %.2f s (drowsy_time 1.5 s), EAR L=%.3f R=%.3f\n", t_on,
                sim.last.left_ear, sim.last.right_ear);
    CHECK(sim.fan());
    CHECK(t_on >= 1.45 && t_on <= 1.9);
    CHECK(sim.last.status == Status::Drowsy);
    CHECK_EQ(sim.monitor.drowsy_events(), 1);
    sim.run(2.0);  // stays on while the eyes stay closed
    CHECK(sim.fan());

    // 3) Eyes open: fan OFF at once, count stays 1.
    std::swap(sim.world, closed);
    sim.frame();
    sim.frame();
    CHECK(!sim.fan());
    CHECK(sim.last.status == Status::Awake);
    CHECK_EQ(sim.monitor.drowsy_events(), 1);

    // 4) Face leaves the picture: fan stays off, tracking stops.
    sim.world.setTo(cv::Scalar(120, 120, 120));
    sim.run(1.0);
    CHECK(!sim.last.face);
    CHECK(!sim.fan());
}
