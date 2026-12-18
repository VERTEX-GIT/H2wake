// End to end without hardware: the Pi app's Monitor + PicoLink write real
// bytes into the Pico firmware core (fake RP2040) and read its replies.
#include <cmath>
#include <cstring>
#include <deque>
#include <string>

#include "../pico/test_support/fake_hal.hpp"
#include "check.hpp"
#include "core.hpp"
#include "pico_link.hpp"
#include "sweep_test.hpp"

using namespace h2wake;
using h2wake::pico::Firmware;
using h2wake::pico::kFanActiveLevel;
using h2wake::pico::testing::FakeHal;
using h2wake::pico::testing::run_loop;

namespace {

// Pi serial port wired to the fake Pico UART (TX->RX both ways).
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

struct Rig {
    FakeHal hal;
    Firmware fw{hal};
    Rig() { fw.start(); }  // as main.cpp does after launching core1
    bool wired = true;
    PicoLink link{"/dev/serial0",
                  [this](const std::string&, std::string* err) -> std::unique_ptr<SerialPort> {
                      if (!wired) {
                          *err = "unplugged";
                          return nullptr;
                      }
                      return std::make_unique<Wire>(&hal);
                  },
                  [this] { return hal.now_ms() / 1000.0; }};
    bool fan() const { return hal.fan_pin == kFanActiveLevel; }
    // The Pi sends every ~33 ms (camera rate); the link rate-limits to 70 ms.
    void stream(char code, bool face, uint32_t count, uint32_t ms) {
        for (uint32_t t = 0; t < ms; t += 33) {
            link.send_state(code, face, 0.2, -0.1, count);
            run_loop(fw, hal, 33);
        }
    }
};

}  // namespace

TEST(e2e_drowsy_turns_fan_on_and_off) {
    Rig r;
    run_loop(r.fw, r.hal, 2500);  // boot: servos attach
    r.stream('A', true, 0, 500);
    CHECK(!r.fan());
    r.stream('D', true, 1, 300);
    CHECK(r.fan());
    r.stream('A', true, 1, 100);
    CHECK(!r.fan());
}

TEST(e2e_pong_reports_protocol_4) {
    Rig r;
    run_loop(r.fw, r.hal, 2500);
    r.stream('N', false, 0, 3000);  // pings go out every 2 s
    r.link.poll();
    CHECK(r.link.status() == PicoLink::Status::Ok);
    CHECK_EQ(r.link.firmware(), std::string("4.0.0"));
    CHECK_EQ(r.link.stats().rx_bad, 0L);
}

TEST(e2e_pi_stops_fan_goes_off) {
    Rig r;
    run_loop(r.fw, r.hal, 2500);
    r.stream('D', true, 1, 300);
    CHECK(r.fan());
    r.link.send_state('S', false, 0, 0, 1, true);  // Monitor::stop()
    run_loop(r.fw, r.hal, 50);
    CHECK(!r.fan());
}

TEST(e2e_pi_crash_fan_off_within_link_timeout) {
    Rig r;
    run_loop(r.fw, r.hal, 2500);
    r.stream('D', true, 1, 300);
    CHECK(r.fan());
    run_loop(r.fw, r.hal, 1100);  // Pi silent
    CHECK(r.fan());               // still inside 1.2 s
    run_loop(r.fw, r.hal, 200);
    CHECK(!r.fan());
}

TEST(e2e_python_app_unframed_packets) {
    Rig r;
    run_loop(r.fw, r.hal, 2500);
    for (int i = 0; i < 5; ++i) {  // pico_tracking.py on main
        r.hal.send_raw("\nH D 120 -45 3\n");
        run_loop(r.fw, r.hal, 70);
    }
    CHECK(!r.fan());
    r.hal.send_raw("\nH A 120 -45 3\n");
    run_loop(r.fw, r.hal, 70);
    CHECK(!r.fan());
}

TEST(e2e_device_view_pose_follows_pico) {
    Rig r;
    run_loop(r.fw, r.hal, 2500);
    // Mount reversed on both axes, as on the real build.
    r.hal.send("set pan direction -1");
    r.hal.send("set tilt direction -1");
    run_loop(r.fw, r.hal, 50);
    r.hal.uart_tx.clear();
    r.link.enable_pose(true);
    CHECK(!r.link.pose().valid);
    r.stream('A', true, 0, 3000);  // face right of centre: pan moves
    r.stream('D', true, 1, 300);   // drowsy: fan on
    r.link.poll();
    PicoLink::Pose p = r.link.pose();
    CHECK(p.valid);
    CHECK_NEAR(p.pan, r.fw.controller().pan.angle, 1.0);
    CHECK_NEAR(p.tilt, r.fw.controller().tilt.angle, 1.0);
    CHECK(p.pan != 90.0);
    CHECK(p.fan);
    CHECK_EQ(p.pan_dir, -1);
    CHECK_EQ(p.tilt_dir, -1);
    CHECK_EQ(r.link.stats().rx_bad, 0L);
    // The Pi still drives the Pico: status polling does not break tracking.
    CHECK(r.fw.controller().state == h2wake::pico::State::Tracking);
}

TEST(e2e_test_button_sweeps_diagonal_and_returns_to_centre) {
    Rig r;
    run_loop(r.fw, r.hal, 2500);
    r.hal.send("set pan min 30");
    r.hal.send("set pan max 150");
    r.hal.send("set tilt min 50");
    r.hal.send("set tilt max 130");
    r.hal.send("set pan direction -1");
    run_loop(r.fw, r.hal, 50);
    r.hal.uart_tx.clear();
    r.link.enable_pose(true);
    r.stream('A', true, 0, 3500);  // tracking moves the head off centre; STAT + show arrive
    PicoLink::Pose p = r.link.pose();
    CHECK(p.valid && p.limits_known);
    CHECK_NEAR(p.pan_min, 30, 1e-6);
    CHECK_NEAR(p.tilt_max, 130, 1e-6);
    CHECK_NEAR(p.pan_p180, 2000, 1e-6);
    CHECK(std::fabs(p.pan - 90) > 3);
    SweepLimits lim{p.pan_min, p.pan_center, p.pan_max, p.tilt_min, p.tilt_center, p.tilt_max,
                    p.pan_dir, p.tilt_dir, p.pan_p0,  p.pan_p180,  p.pan_trim, p.tilt_p0,
                    p.tilt_p180, p.tilt_trim};
    SweepTest sweep;
    double now = r.hal.now_ms() / 1000.0;
    sweep.start(lim, p.pan, p.tilt, now);
    const double t_start = now;
    // Physical servo angle from the last PWM pulse written to each pin.
    auto phys = [&](int gpio) {
        for (auto it = r.hal.servo.rbegin(); it != r.hal.servo.rend(); ++it)
            if (it->gpio == gpio && it->pulse_us) return (it->pulse_us - 1000.0) / 1000.0 * 180.0;
        return -1.0;
    };
    double pan_lo = 999, pan_hi = -999, tilt_lo = 999, tilt_hi = -999;
    bool saw_test = false;
    while (sweep.active()) {
        now = r.hal.now_ms() / 1000.0;
        for (const std::string& c : sweep.tick(now)) r.link.request(c.c_str());
        r.link.send_state('A', true, 0.5, 0.5, 0);  // a face: ignored during TEST
        run_loop(r.fw, r.hal, 20);
        saw_test = saw_test || r.fw.controller().state == h2wake::pico::State::Test;
        pan_lo = std::min(pan_lo, phys(14));
        pan_hi = std::max(pan_hi, phys(14));
        tilt_lo = std::min(tilt_lo, phys(15));
        tilt_hi = std::max(tilt_hi, phys(15));
        if (now - t_start > 60) break;
    }
    double took = now - t_start;
    CHECK(saw_test);
    CHECK(pan_lo < 31 && pan_hi > 149);    // full pan range
    CHECK(tilt_lo < 51 && tilt_hi > 129);  // full tilt range
    CHECK(took < 12);                      // was ~27 s with the 15 deg/s test moves
    // Physically and in the firmware: back at the origin when the sweep ends.
    CHECK_NEAR(phys(14), 90, 2.0);
    CHECK_NEAR(phys(15), 90, 2.0);
    CHECK_NEAR(r.fw.controller().pan.angle, 90, 2.0);
    CHECK_NEAR(r.fw.controller().tilt.angle, 90, 2.0);
    CHECK(r.fw.controller().state != h2wake::pico::State::Test);  // "end": tracking again
    CHECK_EQ(r.link.stats().rx_bad, 0L);
    std::printf("    sweep %.1f s: pan %.0f..%.0f tilt %.0f..%.0f\n", took, pan_lo, pan_hi, tilt_lo, tilt_hi);
}
