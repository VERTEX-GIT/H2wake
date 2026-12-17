// Pico firmware core logic (port of tests/test_pico_firmware.py, parts 1-5):
// parser, axis limits / dead zone / pulse mapping, fan heartbeat,
// controller state machine, calibration record, tick wraparound.
#include <cmath>
#include <cstring>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "check.hpp"
#include "core.hpp"

using namespace h2wake;
using namespace h2wake::pico;

namespace {

std::string unframe_str(const std::string& line, bool require = true) {
    std::vector<char> buf(line.begin(), line.end());
    buf.push_back('\0');
    char* p = proto::unframe(buf.data(), require);
    return p ? std::string(p) : std::string("<none>");
}

std::string frame_str(const char* payload) {
    char out[128];
    proto::frame(payload, out, sizeof(out), false);
    std::string s(out);
    while (!s.empty() && s.back() == '\n') s.pop_back();
    return s;
}

bool target(const char* text, int* x = nullptr, int* y = nullptr) {
    int a = 0, b = 0;
    bool ok = proto::parse_target(text, &a, &b);
    if (x) *x = a;
    if (y) *y = b;
    return ok;
}

Axis make_axis(float direction = 1, AxisConfig cfg = kPanDefaults) {
    cfg.direction = direction;
    return Axis("pan", cfg);
}

}  // namespace

// ---------------------------------------------------------------- protocol

TEST(pico_checksum_round_trip) {
    CHECK_EQ(unframe_str(frame_str("T 120 -45")), std::string("T 120 -45"));
    char lower[32];
    std::snprintf(lower, sizeof(lower), "T 1 2*%02x", proto::checksum("T 1 2", 5));
    CHECK_EQ(unframe_str(lower), std::string("T 1 2"));
    CHECK_EQ(unframe_str("T 120 -45*00"), std::string("<none>"));
    std::string good = frame_str("T 500 300");
    std::string bad = good;
    bad.replace(bad.find("500"), 3, "50");
    CHECK_EQ(unframe_str(bad), std::string("<none>"));
    CHECK_EQ(unframe_str("T 1 2"), std::string("<none>"));
    CHECK_EQ(unframe_str("T 1 2", false), std::string("T 1 2"));
    CHECK_EQ(unframe_str("T 1 2*1"), std::string("<none>"));
    CHECK_EQ(unframe_str("T 1 2*"), std::string("<none>"));
    CHECK_EQ(unframe_str(""), std::string("<none>"));
}

TEST(pico_parse_target) {
    int x, y;
    CHECK(target("T 0 0", &x, &y) && x == 0 && y == 0);
    CHECK(target("T -1000 1000", &x, &y) && x == -1000 && y == 1000);
    CHECK(target("T +5 -7", &x, &y) && x == 5 && y == -7);
    CHECK(!target("T 1001 0"));
    CHECK(!target("T 0 -1001"));
    for (const char* text : {"T", "T 1", "T 1 2 3", "X 1 2", "T a 2", "T 1.5 2", "T 1e3 0", "T 0x10 0",
                             "T - 0", "T 99999999 0", "t 1 2", ""}) {
        if (target(text)) check::fail(__FILE__, __LINE__, std::string("accepted: ") + text);
    }
}

TEST(pico_line_reader) {
    proto::LineReader<kMaxLineLength> r(kPartialLineTimeoutMs);
    auto feed = [&](const std::string& bytes, uint32_t now) {
        std::vector<std::string> out;
        for (unsigned char c : bytes) {
            const char* line = r.push(c, now);
            if (line) out.emplace_back(line);
        }
        return out;
    };
    CHECK(feed("T 1", 0).empty());
    CHECK(feed("0 2", 10).empty());
    auto lines = feed("0\nT 3 4\n", 20);
    CHECK_EQ(lines.size(), 2u);
    CHECK_EQ(lines[0], std::string("T 10 20"));
    CHECK_EQ(feed("\r\n\r\nP\r\n", 30).size(), 1u);
    lines = feed(std::string("T 1\xff" "0 2\nT 5 6\n"), 40);
    CHECK(lines.size() == 1 && lines[0] == "T 5 6");
    lines = feed(std::string(80, 'X') + "\nP\n", 50);
    CHECK(lines.size() == 1 && lines[0] == "P");
    feed("T 900", 100);  // sender stopped mid-line
    lines = feed("P\n", 300);
    CHECK(lines.size() == 1 && lines[0] == "P");
    feed("T 9", 400);
    lines = feed("0 1\n", 420);
    CHECK(lines.size() == 1 && lines[0] == "T 90 1");
}

TEST(pico_parse_finite) {
    float v = 0;
    CHECK(parse_finite("95", 2, &v) && v == 95.0f);
    CHECK(parse_finite("-1", 2, &v) && v == -1.0f);
    CHECK(parse_finite("1e3", 3, &v) && v == 1000.0f);
    CHECK(parse_finite("2.5", 3, &v) && v == 2.5f);
    CHECK(!parse_finite("nan", 3, &v));
    CHECK(!parse_finite("inf", 3, &v));
    CHECK(!parse_finite("-inf", 4, &v));
    CHECK(!parse_finite("0x10", 4, &v));
    CHECK(!parse_finite("12a", 3, &v));
    CHECK(!parse_finite("", 0, &v));
}

// ---------------------------------------------------------------- axis

TEST(pico_axis_dead_zone) {
    Axis a = make_axis();
    for (int offset : {0, 50, -50, kDeadZone, -kDeadZone}) CHECK(!a.track_step(offset, 100));
    CHECK_EQ(a.angle, 90.0f);
    CHECK(a.track_step(kDeadZone + 50, 100));
    CHECK(a.angle > 90);
}

TEST(pico_axis_speed_direction_and_limits) {
    Axis a = make_axis();
    a.track_step(1000, 100);
    CHECK_NEAR(a.angle, 90 + kMaxSpeedDps * 0.1, 1e-4);

    Axis p = make_axis(1), n = make_axis(-1), c = make_axis(1);
    p.track_step(800, 100);
    n.track_step(800, 100);
    c.track_step(-800, 100);
    CHECK(p.angle > 90);
    CHECK(n.angle < 90);
    CHECK(c.angle < 90);
    CHECK(!make_axis().track_step(1000, 0));

    Axis l = make_axis();
    for (int i = 0; i < 500; ++i) l.track_step(1000, 100);
    CHECK_EQ(l.angle, 120.0f);
    CHECK(!l.track_step(1000, 100));
    for (int i = 0; i < 500; ++i) l.track_step(-1000, 100);
    CHECK_EQ(l.angle, 60.0f);
}

TEST(pico_axis_pulse_mapping_trim_clamp) {
    AxisConfig full = kPanDefaults;
    full.min = 0;
    full.max = 180;
    Axis a("pan", full);
    CHECK_EQ(a.pulse_us(0), 1000.0f);
    CHECK_EQ(a.pulse_us(90), 1500.0f);
    CHECK_EQ(a.pulse_us(180), 2000.0f);

    AxisConfig trim = kPanDefaults;
    trim.trim_us = 20;
    CHECK_EQ(Axis("pan", trim).pulse_us(90), 1520.0f);

    AxisConfig wild = full;
    wild.pulse_0_us = 0;
    wild.pulse_180_us = 5000;
    Axis w("pan", wild);
    CHECK_EQ(w.pulse_us(0), kPulseAbsMinUs);
    CHECK_EQ(w.pulse_us(180), kPulseAbsMaxUs);

    AxisConfig rev = full;
    rev.pulse_0_us = 2000;
    rev.pulse_180_us = 1000;
    Axis r("pan", rev);
    CHECK_EQ(r.pulse_us(0), 2000.0f);
    CHECK_EQ(r.pulse_us(180), 1000.0f);
}

TEST(pico_axis_config_validation) {
    AxisConfig c = kPanDefaults;
    c.center = 150;
    CHECK_EQ(Axis("pan", c).center(), 120.0f);

    Axis a = make_axis();
    AxisConfig bad = kPanDefaults;
    bad.min = 120;
    bad.max = 60;
    const char* why = nullptr;
    CHECK(!a.configure(bad, &why));
    CHECK(why != nullptr);
    bad = kPanDefaults;
    bad.max = 200;
    CHECK(!a.configure(bad));
    bad = kPanDefaults;
    bad.center = std::numeric_limits<float>::quiet_NaN();
    CHECK(!a.configure(bad));
    // all-or-nothing: the axis is unchanged after a rejected config
    CHECK_EQ(a.minimum(), 60.0f);
    CHECK_EQ(a.maximum(), 120.0f);
    // direction truncates like int(): -0.5 -> 0 -> +1
    c = kPanDefaults;
    c.direction = -0.5f;
    CHECK_EQ(Axis("pan", c).direction(), 1);
    c.direction = -3;
    CHECK_EQ(Axis("pan", c).direction(), -1);
}

TEST(pico_axis_move_to_slew) {
    Axis a = make_axis();
    CHECK(a.move_to(200, 10));
    CHECK_EQ(a.goal, 120.0f);
    a.slew_step(1000);
    CHECK_NEAR(a.angle, 100, 1e-4);
    for (int i = 0; i < 10; ++i) a.slew_step(1000);
    CHECK_EQ(a.angle, 120.0f);
    CHECK(a.at_goal());
    CHECK(!make_axis().move_to(std::numeric_limits<float>::quiet_NaN()));
    CHECK(!make_axis().move_to(std::numeric_limits<float>::infinity()));
}

// ---------------------------------------------------------------- fan

namespace {

using Segments = std::vector<std::pair<int, uint32_t>>;

// Feed (level, duration) segments every `step` ms; returns (t, on) samples.
std::vector<std::pair<uint32_t, bool>> run_signal(FanHeartbeat& hb, const Segments& segs, uint32_t* t,
                                                  uint32_t step = 5) {
    std::vector<std::pair<uint32_t, bool>> out;
    for (auto& seg : segs) {
        uint32_t end = *t + seg.second;
        while (ticks_diff(end, *t) > 0) {
            out.emplace_back(*t, hb.update(seg.first, *t));
            *t += step;
        }
    }
    return out;
}

Segments heartbeat(int periods) {
    Segments s;
    for (int i = 0; i < periods; ++i) {
        s.push_back({1, 200});
        s.push_back({0, 200});
    }
    return s;
}

bool any_on(const std::vector<std::pair<uint32_t, bool>>& out) {
    for (auto& s : out)
        if (s.second) return true;
    return false;
}

void heartbeat_on_then_timeout(uint32_t start) {
    FanHeartbeat hb(0, start);
    uint32_t t = start;
    auto out = run_signal(hb, heartbeat(5), &t);
    uint32_t first_on = 0;
    bool found = false;
    for (auto& s : out) {
        if (s.second) {
            first_on = s.first;
            found = true;
            break;
        }
    }
    CHECK(found);
    CHECK(ticks_diff(first_on, start) < 500);
    CHECK(out.back().second);
    uint32_t quiet_start = t;
    out = run_signal(hb, {{0, 1500}}, &t);
    for (auto& s : out) {
        if (!s.second) {
            CHECK(ticks_diff(s.first, quiet_start) <= kFanTimeoutMs);
            break;
        }
    }
    CHECK(!out.back().second);
}

}  // namespace

TEST(pico_fan_valid_heartbeat_on_then_timeout) { heartbeat_on_then_timeout(0); }

TEST(pico_fan_single_glitch_and_short_spikes) {
    FanHeartbeat hb(0, 0);
    uint32_t t = 0;
    CHECK(!any_on(run_signal(hb, {{0, 100}, {1, 30}, {0, 2000}}, &t)));
    FanHeartbeat hb2(0, 0);
    t = 0;
    Segments spikes;
    for (int i = 0; i < 10; ++i) {
        spikes.push_back({1, 5});
        spikes.push_back({0, 200});
    }
    CHECK(!any_on(run_signal(hb2, spikes, &t)));
}

TEST(pico_fan_debounce_1ms_resolution) {
    // core1 samples at 1 kHz: a 14 ms high pulse must not count, 15 ms+ must.
    FanHeartbeat hb(0, 0);
    uint32_t t = 0;
    Segments s;
    for (int i = 0; i < 6; ++i) {
        s.push_back({1, 14});
        s.push_back({0, 386});
    }
    CHECK(!any_on(run_signal(hb, s, &t, 1)));
    FanHeartbeat hb2(0, 0);
    t = 0;
    s.clear();
    for (int i = 0; i < 6; ++i) {
        s.push_back({1, 40});
        s.push_back({0, 360});
    }
    CHECK(any_on(run_signal(hb2, s, &t, 1)));
}

TEST(pico_fan_fast_noise_ignored) {
    FanHeartbeat hb(0, 0);
    uint32_t t = 0;
    Segments s;
    for (int i = 0; i < 20; ++i) {
        s.push_back({1, 30});
        s.push_back({0, 30});
    }
    CHECK(!any_on(run_signal(hb, s, &t)));
}

TEST(pico_fan_fast_noise_turns_running_fan_off) {
    FanHeartbeat hb(0, 0);
    uint32_t t = 0;
    run_signal(hb, heartbeat(3), &t);
    CHECK(hb.on());
    Segments s;
    for (int i = 0; i < 4; ++i) {
        s.push_back({1, 30});
        s.push_back({0, 30});
    }
    auto out = run_signal(hb, s, &t);
    CHECK(!hb.on());
    CHECK(!out.back().second);
    CHECK(hb.edges() <= 1);  // must start counting again
}

TEST(pico_fan_stuck_high_turns_off) {
    FanHeartbeat hb(0, 0);
    uint32_t t = 0;
    run_signal(hb, heartbeat(3), &t);
    auto out = run_signal(hb, {{1, 2000}}, &t);
    CHECK(!out.back().second);
}

TEST(pico_fan_high_at_boot_is_not_an_edge) {
    FanHeartbeat hb(1, 0);
    uint32_t t = 0;
    CHECK(!any_on(run_signal(hb, {{1, 3000}}, &t)));
}

TEST(pico_fan_slow_edges_do_not_form_heartbeat) {
    FanHeartbeat hb(0, 0);
    uint32_t t = 0;
    Segments s;
    for (int i = 0; i < 4; ++i) {
        s.push_back({1, 100});
        s.push_back({0, 1100});
    }
    CHECK(!any_on(run_signal(hb, s, &t)));
}

TEST(pico_fan_force_is_bounded) {
    FanHeartbeat hb(0, 0);
    hb.force(0, 60000);
    CHECK(hb.update(0, kFanTestMaxMs - 1));
    CHECK(!hb.update(0, kFanTestMaxMs + 1));
    FanHeartbeat cancel(0, 0);
    cancel.force(0, 3000);
    cancel.force(10, -5);  // negative -> 0 -> cancels
    CHECK(!cancel.update(0, 20));
}

TEST(pico_fan_task_shared_words) {
    FanShared shared;
    FanTask task(0, 0);
    task.step(0, 1, shared);
    CHECK_EQ(shared.alive, 1u);
    CHECK_EQ(shared.on, 0u);
    fan_request_force(shared, 1000);
    CHECK(task.step(0, 2, shared));
    CHECK_EQ(shared.on, 1u);
    CHECK(task.step(0, 900, shared));
    CHECK(!task.step(0, 1003, shared));
    // force is consumed once: same seq does not re-trigger
    CHECK(!task.step(0, 1004, shared));
    fan_request_force(shared, 99999);  // clamped to 5 s
    CHECK_EQ(shared.force_ms, static_cast<uint32_t>(kFanTestMaxMs));
    CHECK(task.step(0, 2000, shared));
    shared.kill = 1;
    CHECK(!task.step(0, 2001, shared));
    CHECK_EQ(shared.on, 0u);
    CHECK_EQ(shared.alive, 7u);
}

TEST(pico_core1_monitor) {
    Core1Monitor m;
    m.reset(0, 5);
    CHECK(m.alive(100, 5));
    CHECK(m.alive(200, 6));
    CHECK(m.alive(200 + kCore1StallMs - 1, 6));
    CHECK(!m.alive(200 + kCore1StallMs, 6));
    CHECK(m.alive(600, 7));
}

// ---------------------------------------------------------------- controller

namespace {
struct Rig {
    Axis pan{"pan", kPanDefaults};
    Axis tilt{"tilt", kTiltDefaults};
    Controller ctrl{pan, tilt, 0};
    explicit Rig(uint32_t start = 0) : ctrl(pan, tilt, start) { ctrl.attached(start); }
};
}  // namespace

static void tracking_hold_return_idle(uint32_t start) {
    Rig r(start);
    Controller& c = r.ctrl;
    uint32_t t = start;
    for (int i = 0; i < 20; ++i) {
        t += 70;
        c.on_packet(t);
        c.on_target(1000, 0, t);
        c.tick(t);
    }
    CHECK(c.state == State::Tracking);
    float moved = r.pan.angle;
    CHECK(moved > 90);
    t += kTargetStaleMs + 10;
    c.tick(t);
    CHECK(c.state == State::Hold);
    t += kReturnAfterMs - 100;
    c.tick(t);
    CHECK(c.state == State::Hold);
    CHECK_EQ(r.pan.angle, moved);
    t += 200;
    c.tick(t);
    CHECK(c.state == State::Return);
    for (int i = 0; i < 300; ++i) {
        t += 20;
        c.tick(t);
    }
    CHECK(c.state == State::Idle);
    CHECK_EQ(r.pan.angle, 90.0f);
}

TEST(pico_controller_tracking_hold_return_idle) { tracking_hold_return_idle(0); }

TEST(pico_controller_return_is_slow) {
    Rig r;
    r.pan.angle = 120;
    r.ctrl.enter(State::Hold, 0);
    r.ctrl.tick(kReturnAfterMs);
    float before = r.pan.angle;
    r.ctrl.tick(kReturnAfterMs + 100);
    CHECK(before - r.pan.angle <= kReturnSpeedDps * 0.1 + 1e-4);
}

TEST(pico_controller_resume_does_not_jump) {
    Rig r;
    r.ctrl.on_target(1000, 1000, 0);
    r.ctrl.tick(10000);
    float before = r.pan.angle;
    r.ctrl.on_target(1000, 1000, 10000);
    CHECK_EQ(r.pan.angle, before);
    r.ctrl.on_target(1000, 1000, 10070);
    CHECK(r.pan.angle > before);
}

TEST(pico_controller_min_update_and_step_cap) {
    Rig r;
    r.ctrl.on_target(1000, 0, 0);
    r.ctrl.on_target(1000, 0, 70);
    float angle = r.pan.angle;
    CHECK(!r.ctrl.on_target(1000, 0, 80));
    CHECK_EQ(r.pan.angle, angle);

    Rig s;
    s.ctrl.on_target(1000, 0, 0);
    s.ctrl.on_target(1000, 0, 300);
    CHECK_NEAR(s.pan.angle, 90 + kMaxSpeedDps * kMaxStepMs / 1000.0, 1e-4);
}

TEST(pico_controller_boot_ignores_targets) {
    Axis pan("pan", kPanDefaults), tilt("tilt", kTiltDefaults);
    Controller c(pan, tilt, 0);
    CHECK(!c.on_target(1000, 1000, 10));
    CHECK(c.state == State::Boot);
}

TEST(pico_controller_test_mode_timeout) {
    Rig r;
    r.ctrl.start_test(0, 1000);
    CHECK(!r.ctrl.on_target(1000, 1000, 100));
    CHECK_EQ(r.pan.angle, 90.0f);
    r.ctrl.tick(1001);
    CHECK(r.ctrl.state == State::Hold);
}

TEST(pico_controller_sweep_sequence) {
    Rig r;
    r.ctrl.start_test(0);
    r.ctrl.set_sweep(r.pan);
    bool saw_min = false, saw_max = false;
    uint32_t t = 0;
    for (int i = 0; i < 2000; ++i) {
        t += 20;
        r.ctrl.tick(t);
        long rounded = std::lround(r.pan.angle);
        saw_min |= rounded == 60;
        saw_max |= rounded == 120;
    }
    CHECK(saw_min);
    CHECK(saw_max);
    CHECK_EQ(r.pan.angle, 90.0f);
}

TEST(pico_controller_link_events) {
    Rig r;
    r.ctrl.on_packet(0);
    CHECK(r.ctrl.link_up);
    r.ctrl.tick(kLinkTimeoutMs + 1);
    CHECK(!r.ctrl.link_up);
    r.ctrl.on_packet(kLinkTimeoutMs + 50);
    CHECK(r.ctrl.link_up);
    CHECK(r.ctrl.has_event("link lost"));
    CHECK(r.ctrl.has_event("link up"));
    CHECK(r.ctrl.has_event("state BOOT -> IDLE attached"));
}

TEST(pico_controller_hold_reason_link_lost) {
    Rig r;
    r.ctrl.on_packet(0);
    r.ctrl.on_target(1000, 0, 0);
    r.ctrl.tick(kLinkTimeoutMs);  // link times out first, then stale target
    CHECK(r.ctrl.state == State::Hold);
    CHECK(r.ctrl.has_event("state TRACKING -> HOLD link lost"));
}

// ---------------------------------------------------------------- calibration

TEST(pico_calibration_round_trip) {
    AxisConfig pan = kPanDefaults, tilt = kTiltDefaults;
    pan.center = 95;
    tilt.direction = -1;
    CalRecord rec;
    encode_calibration(pan, tilt, &rec);
    CalLoad load = decode_calibration(reinterpret_cast<const uint8_t*>(&rec), sizeof(rec));
    CHECK(load.status == CalStatus::Ok);
    CHECK_EQ(load.pan.center, 95.0f);
    CHECK_EQ(load.tilt.direction, -1.0f);
    CHECK_EQ(load.pan.gpio, 14);
    CHECK_EQ(std::string(load.errors), std::string(""));
}

TEST(pico_calibration_merge_rejections) {
    // Like merge_calibration(): bad field ignored, invalid axis -> defaults.
    CalRecord rec;
    AxisConfig pan = kPanDefaults, tilt = kTiltDefaults;
    pan.center = 95;
    pan.direction = -1;
    pan.min = std::numeric_limits<float>::quiet_NaN();
    tilt.min = 150;
    tilt.max = 100;
    encode_calibration(pan, tilt, &rec);
    CalLoad load = decode_calibration(reinterpret_cast<const uint8_t*>(&rec), sizeof(rec));
    CHECK(load.status == CalStatus::Ok);
    CHECK_EQ(load.pan.center, 95.0f);
    CHECK_EQ(load.pan.direction, -1.0f);
    CHECK_EQ(load.pan.gpio, 14);
    CHECK_EQ(load.pan.min, 60.0f);
    CHECK_EQ(load.tilt.min, kTiltDefaults.min);
    CHECK_EQ(load.tilt.max, kTiltDefaults.max);
    std::string errors(load.errors);
    CHECK(errors.find("pan.min") != std::string::npos);
    CHECK(errors.find("tilt") != std::string::npos);
}

TEST(pico_calibration_crc_and_garbage) {
    AxisConfig pan = kPanDefaults;
    pan.center = 100;
    CalRecord rec;
    encode_calibration(pan, kTiltDefaults, &rec);
    uint8_t raw[sizeof(rec)];
    std::memcpy(raw, &rec, sizeof(rec));
    raw[12] ^= 0x01;  // flip one bit in pan data
    CalLoad load = decode_calibration(raw, sizeof(raw));
    CHECK(load.status == CalStatus::Corrupt);
    CHECK_EQ(load.pan.center, 90.0f);

    uint8_t erased[sizeof(rec)];
    std::memset(erased, 0xFF, sizeof(erased));
    CHECK(decode_calibration(erased, sizeof(erased)).status == CalStatus::Empty);

    uint8_t junk[sizeof(rec)];
    for (size_t i = 0; i < sizeof(junk); ++i) junk[i] = static_cast<uint8_t>(i * 37);
    CHECK(decode_calibration(junk, sizeof(junk)).status == CalStatus::Corrupt);

    rec.version = 99;
    rec.crc = crc32(&rec, offsetof(CalRecord, crc));
    CHECK(decode_calibration(reinterpret_cast<const uint8_t*>(&rec), sizeof(rec)).status == CalStatus::Corrupt);
    CHECK(decode_calibration(raw, 10).status == CalStatus::Empty);
    CHECK_EQ(crc32("123456789", 9), 0xCBF43926u);  // standard check value
}

// ---------------------------------------------------------------- wraparound

TEST(pico_ticks_wraparound) {
    CHECK_EQ(ticks_diff(5u, 0xFFFFFFFBu), 10);
    CHECK_EQ(ticks_diff(0xFFFFFFFBu, 5u), -10);
    CHECK_EQ(ticks_add(0xFFFFFFFFu, 2), 1u);
    // The same scenarios with the clock crossing 0xFFFFFFFF mid-test.
    heartbeat_on_then_timeout(0xFFFFFFFFu - 700);
    tracking_hold_return_idle(0xFFFFFFFFu - 1000);
    FanHeartbeat hb(0, 0xFFFFFFFFu - 10);
    hb.force(0xFFFFFFFFu - 10, 3000);
    CHECK(hb.update(0, 100));
    CHECK(hb.update(0, 2988));
    CHECK(!hb.update(0, 2990));
    Rig r(0xFFFFFFFFu - 100);
    r.ctrl.start_test(0xFFFFFFFFu - 100, 1000);
    r.ctrl.tick(800);
    CHECK(r.ctrl.state == State::Test);
    r.ctrl.tick(900);
    CHECK(r.ctrl.state == State::Hold);
}
