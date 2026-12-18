// H2WAKE drowsiness monitor -- C++ version.
//
//   +------------------------------------------------------------------+
//   |  RUNS ON THE RASPBERRY PI 4B.  Not the Pico firmware              |
//   |  (that is cpp/pico -> h2wake_pico.uf2).  Start: scripts/run_cpp.sh |
//   +------------------------------------------------------------------+
//
// Threads / cores (Pi 4B, 4 cores):
//   core 0  capture      camera -> newest-frame slot (no queue)
//   core 1  control      results -> drowsiness -> Pico state packet, UI
//   core 2-3 inference   mirror + Face Landmarker (ONNX Runtime, 2 threads)
#include <atomic>
#include <chrono>
#include <climits>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <cstdio>
#include <string>
#include <sys/stat.h>
#include <unistd.h>

#if defined(__APPLE__)
#include <mach-o/dyld.h>
#endif

#include <opencv2/highgui.hpp>

#include "affinity.hpp"
#include "camera.hpp"
#include "config.hpp"
#include "inference.hpp"
#include "log.hpp"
#include "monitor.hpp"
#include "device_view.hpp"
#include "pico_link.hpp"
#include "sweep_test.hpp"

using namespace h2wake;

namespace {

constexpr int kWidth = 640, kHeight = 480;
constexpr const char* kWindow = "H2WAKE";
constexpr int kDeviceViewWidth = 360;  // 3D device panel right of the 640x480 image
constexpr double kStatsInterval = 30.0;
constexpr int kExitOk = 0, kExitError = 1, kExitConfig = 2;

std::atomic<bool> g_stop{false};
void on_signal(int) { g_stop = true; }

double monotonic() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

bool exists(const std::string& p) {
    struct stat st;
    return ::stat(p.c_str(), &st) == 0;
}

// Repository root, from the executable location (cpp/build/h2wake).
std::string repo_root(const char* argv0) {
    char buf[PATH_MAX] = {};
#if defined(__linux__)
    ssize_t n = ::readlink("/proc/self/exe", buf, sizeof buf - 1);
    std::string exe = n > 0 ? std::string(buf, n) : argv0;
#elif defined(__APPLE__)
    uint32_t size = sizeof buf;
    std::string exe = _NSGetExecutablePath(buf, &size) == 0 ? buf : argv0;
#else
    std::string exe = argv0;
#endif
    char real[PATH_MAX];
    if (::realpath(exe.c_str(), real)) exe = real;
    std::string dir = exe.substr(0, exe.rfind('/'));
    for (int up = 0; up < 3; ++up) {
        if (exists(dir + "/cpp/models")) return dir;
        dir = dir.substr(0, dir.rfind('/'));
    }
    return ".";
}

std::string resolve(const std::string& root, const std::string& path) {
    return path.empty() || path[0] == '/' ? path : root + "/" + path;
}

class PicoAdapter : public PicoOut {
public:
    explicit PicoAdapter(PicoLink& l) : l_(l) {}
    void send_state(char code, bool face, double x, double y, uint32_t count, bool force) override {
        l_.send_state(code, face, x, y, count, force);
    }
    void poll() override { l_.poll(); }

private:
    PicoLink& l_;
};

}  // namespace

int main(int argc, char** argv) {
    const std::string root = repo_root(argv[0]);
    ParseResult parsed = parse_args(argc, argv, root + "/h2wake.conf");
    if (parsed.help) {
        std::fputs(usage(), stdout);
        return kExitOk;
    }
    Settings s = parsed.settings;
    if (s.model_dir == "models") s.model_dir = "cpp/models";
    s.model_dir = resolve(root, s.model_dir);
    s.log_dir = resolve(root, s.log_dir);
    for (const auto& model : {"/face_detector.onnx", "/face_landmarks_detector.onnx"})
        if (!exists(s.model_dir + model)) parsed.problems.push_back("model missing: " + s.model_dir + model);
    if (!parsed.problems.empty()) {
        for (const auto& p : parsed.problems) std::fprintf(stderr, "[H2WAKE] config error: %s\n", p.c_str());
        return kExitConfig;
    }

    EarCalibration calibration;
    if (s.calibrate_ear) {
        s.pico_port.clear();
        std::puts("Keep both eyes open for 40 valid samples. UART disabled.");
    }
    log::Level level;
    log::parse_level(s.log_level, &level);
    if (!log::init(level, s.log_dir)) std::fprintf(stderr, "[H2WAKE] file logging disabled (%s)\n", s.log_dir.c_str());
    LOG_I("h2wake", "H2WAKE (C++) start: camera=%s pico_port=%s ear_threshold=%.2f drowsy_time=%.1fs "
          "headless=%d threads=%d pin_cores=%d",
          s.camera.c_str(), s.pico_port.empty() ? "-" : s.pico_port.c_str(),
          s.ear_threshold, s.drowsy_time, s.headless,
          s.threads, s.pin_cores);

    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);
    std::signal(SIGPIPE, SIG_IGN);

#if defined(__linux__)
    if (!s.headless && !std::getenv("DISPLAY") && !std::getenv("WAYLAND_DISPLAY")) {
        LOG_E("h2wake", "No desktop display found. Run on the Pi desktop, or add --headless.");
        return kExitError;
    }
#endif

    CorePlan plan;
    bool pin = s.pin_cores && cpu_count() >= 4;
    if (!pin) plan = CorePlan{{}, {}, {}};
    LOG_I("h2wake", "cores: capture=%s control=%s inference=%s (%d CPUs)", describe(plan.capture).c_str(),
          describe(plan.control).c_str(), describe(plan.inference).c_str(), cpu_count());
    pin_current_thread(plan.control, "h2w-control");

    int exit_code = kExitOk;
    try {
        std::unique_ptr<PicoLink> link;
        std::unique_ptr<PicoAdapter> pico_out;
        if (!s.pico_port.empty()) {
            link = std::make_unique<PicoLink>(s.pico_port);
            pico_out = std::make_unique<PicoAdapter>(*link);
        } else {
            LOG_I("h2wake", "Preview mode: no Pico configured (set pico_port); no fan, servos or OLED");
        }

        CameraStream camera(s.camera, kWidth, kHeight, open_source, plan.capture);
        FaceMeshOptions fm;
        fm.model_dir = s.model_dir;
        fm.threads = s.threads;
        fm.spin = s.spin;
        InferenceWorker worker(camera, [fm] { return std::make_unique<FaceMesh>(fm); }, kWidth, kHeight,
                               plan.inference);
        camera.start();
        worker.start();

        Monitor monitor(s, pico_out.get());
        if (!s.headless) cv::namedWindow(kWindow, cv::WINDOW_AUTOSIZE);
        cv::Mat canvas(kHeight, kWidth, CV_8UC3);
        // Live 3D view of the device beside the camera image (Pico angles).
        DeviceView device;
        bool show_device = false;
        if (!s.headless) {
            std::string why;
            show_device = device.load(root + "/cpp/twin/assets", &why);
            if (!show_device) LOG_W("h2wake", "Device view off: %s", why.c_str());
            else if (link) link->enable_pose(true);
        }
        cv::Mat panel, screen;
        SweepTest sweep;
        int panel_x = kWidth;           // where the panel starts in the window
        static bool test_clicked = false;  // set by the mouse callback
        if (show_device) {
            cv::setMouseCallback(
                kWindow,
                [](int event, int x, int y, int, void* data) {
                    if (event != cv::EVENT_LBUTTONUP) return;
                    int px = *static_cast<int*>(data);
                    if (DeviceView::test_button(kDeviceViewWidth, kHeight).contains(cv::Point(x - px, y))) test_clicked = true;
                },
                &panel_x);
        }
        auto toggle_test = [&](double now) {
            if (!link) return;
            if (sweep.active()) {
                sweep.cancel();
                link->request("center");
                link->request("end");
                LOG_I("h2wake", "TEST sweep stopped");
                return;
            }
            PicoLink::Pose p = link->pose();
            if (!p.valid || !p.limits_known) {
                LOG_W("h2wake", "TEST: Pico angles/limits not known yet");
                return;
            }
            SweepLimits lim{p.pan_min, p.pan_center, p.pan_max, p.tilt_min, p.tilt_center, p.tilt_max,
                            p.pan_dir, p.tilt_dir,  p.pan_p0,     p.pan_p180, p.pan_trim,  p.tilt_p0,
                            p.tilt_p180, p.tilt_trim};
            sweep.start(lim, p.pan, p.tilt, now);
            LOG_I("h2wake", "TEST sweep: pan %.0f..%.0f tilt %.0f..%.0f (%.0f s)", p.pan_min, p.pan_max, p.tilt_min,
                  p.tilt_max, sweep.duration());
        };
        auto present = [&](const cv::Mat& frame) {
            if (!show_device) {
                cv::imshow(kWindow, frame);
                return;
            }
            DevicePose pose;
            if (link) {
                PicoLink::Pose p = link->pose();
                pose.valid = p.valid;
                pose.pan = p.pan;
                pose.tilt = p.tilt;
                pose.pan_dir = p.pan_dir;
                pose.tilt_dir = p.tilt_dir;
                pose.fan = p.fan;
                pose.state = link->pico_state();
                pose.test_ready = p.valid && p.limits_known;
            }
            pose.test_running = sweep.active();
            if (sweep.active()) {
                // Raw-pulse sweep: the Pico's reported angle stays put, show the driven one.
                sweep.angles(monotonic(), &pose.pan, &pose.tilt);
                pose.valid = true;
            }
            pose.test_progress = sweep.progress(monotonic());
            panel_x = frame.cols;
            device.render(pose, kDeviceViewWidth, frame.rows, &panel);
            cv::hconcat(frame, panel, screen);
            cv::imshow(kWindow, screen);
        };
        InferenceOutput out;
        uint64_t seq = 0;
        double next_stats = monotonic() + kStatsInterval;
        const double fatal_stall = std::max(10.0, 4 * s.inference_timeout);

        while (!g_stop) {
            View view;
            bool have_frame = worker.wait_output(seq, 0.25, &out);
            double now = monotonic();
            if (have_frame) {
                seq = out.seq;
                view = monitor.on_output(out, now);
                if (s.calibrate_ear && view.face) {
                    if (auto value = calibration.add(view.left_ear, view.right_ear)) {
                        std::printf("Suggested ear_threshold = %.3f (verify before use)\n", *value);
                        break;
                    }
                }
            } else {
                view = monitor.on_idle(now, camera.age(), camera.error(), worker.busy_for(), worker.ready(),
                                       worker.error());
                if (worker.busy_for() > fatal_stall) {
                    LOG_E("h2wake", "Fatal: inference stuck for %.0fs; exiting so run.sh restarts",
                          worker.busy_for());
                    monitor.set_safe("inference stuck");
                    monitor.stop();
                    log::shutdown();
                    std::_Exit(kExitError);  // the stuck thread cannot be joined
                }
            }

            if (!s.headless) {
                std::string footer = std::string("AI ") + (worker.ready() ? "OK" : "RESTARTING");
                if (link) footer += " | PICO " + link->describe();
                if (s.calibrate_ear) footer += " | CAL: keep eyes open";
                else if (link) footer += monitor.warning_active() ? " | FAN CMD ON" : " | FAN CMD off";
                if (have_frame && out.ok && view.status != Status::AiError) {
                    draw(out.frame, view, monitor.fps(), footer, s.ear_threshold);
                    present(out.frame);
                } else if (view.status == Status::NoCamera || view.status == Status::AiError) {
                    draw_message(canvas, view, footer);
                    present(canvas);
                }
                int key = cv::waitKey(1) & 0xFF;
                if (show_device && (test_clicked || key == 't' || key == 'T')) {
                    test_clicked = false;
                    toggle_test(monotonic());
                }
                if (link) {
                    for (const std::string& cmd : sweep.tick(monotonic())) link->request(cmd.c_str());
                }
                if (key == 'q' || key == 27) {
                    LOG_I("h2wake", "Quit key pressed");
                    break;
                }
                try {
                    if (cv::getWindowProperty(kWindow, cv::WND_PROP_VISIBLE) < 1) {
                        LOG_I("h2wake", "Window closed");
                        break;
                    }
                } catch (const cv::Exception&) {
                    break;
                }
            }

            if (now >= next_stats) {
                next_stats = now + kStatsInterval;
                std::string pico;
                if (link) {
                    const auto& st = link->stats();
                    pico = " pico=" + link->describe() + " sent=" + std::to_string(st.sent) +
                           " uart_errors=" + std::to_string(st.errors) + " reconnects=" + std::to_string(st.reconnects);
                }
                LOG_I("h2wake", "STATS fps=%.1f infer_avg=%.0fms ai=%s ai_restarts=%d camera_reopens=%d "
                      "drowsy_events=%d%s", monitor.fps(), worker.take_average_ms(),
                      worker.ready() ? "OK" : "RESTARTING", worker.restarts(), camera.reopens(),
                      monitor.drowsy_events(), pico.c_str());
            }
        }
        if (g_stop) LOG_I("h2wake", "Signal received, stopping");
        monitor.set_safe("shutdown");
        monitor.stop();
        worker.stop();
        camera.stop();
        if (!s.headless) cv::destroyAllWindows();
    } catch (const std::exception& e) {
        LOG_E("h2wake", "Fatal: %s", e.what());
        exit_code = kExitError;
    }
    LOG_I("h2wake", "Program terminated.");
    log::shutdown();
    return exit_code;
}
