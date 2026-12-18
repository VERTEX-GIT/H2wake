// Pico firmware core logic: protocol-3 parser, axis limits / dead zone /
// pulse mapping, controller state machine, display snapshot seqlock, OLED
// rendering, calibration record (v1 + v2), tick wraparound.
#include <cmath>
#include <cstring>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "check.hpp"
#include "core.hpp"
#include "font8x8.hpp"
#include "oled.hpp"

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

bool state(const char* text, proto::HostState* out = nullptr) {
    proto::HostState st;
    bool ok = proto::parse_state(text, &st);
    if (out) *out = st;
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

TEST(pico_parse_state_packets) {
    proto::HostState st;
    CHECK(state("H D 120 -45 3", &st));
    CHECK(st.code == 'D' && st.face && st.x == 120 && st.y == -45 && st.count == 3u);
    CHECK(state("H A -1000 1000 0", &st) && st.face);
    CHECK(state("H C +5 -7 999999", &st) && st.x == 5 && st.count == 999999u);
    CHECK(state("H N 2000 2000 7", &st) && !st.face && st.count == 7u);
    CHECK(state("H S 2000 2000 0", &st) && !st.face);
    for (char c : std::string("NIOCADS")) CHECK(proto::valid_state_code(c));
    const char* bad[] = {
        "H D 1001 0 1",   "H D 0 -1001 1",  "H N 0 0 1",       "H S 120 -45 1",   "H N 2000 0 1",
        "H D 2000 2000 1", "H D 1 2 -1",    "H D 1 2 1000000", "H X 1 2 3",       "H DD 1 2 3",
        "H d 1 2 3",       "H D 1 2",        "H D 1 2 3 4",     "H D a 2 3",       "H D 1.5 2 3",
        "h D 1 2 3",       "HD 1 2 3",       "",                "T 1 2",           "N",
        "H D 0x1 2 3",     "H D 1e3 0 1",    "H D 1 2 3*",
    };
    for (const char* text : bad) {
        if (state(text)) check::fail(__FILE__, __LINE__, std::string("accepted: ") + text);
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

// ---------------------------------------------------------------- core1 hand-over

TEST(pico_snapshot_seqlock) {
    SnapshotChannel ch;
    DisplaySnapshot a;
    a.link = LinkView::Online;
    a.code = 'D';
    a.tracking = true;
    a.fan = true;
    a.controller = OledController::SSD1306;
    a.count = 123456;
    ch.publish(a);
    DisplaySnapshot b;
    CHECK(ch.read(&b));
    CHECK(a == b);
    CHECK_EQ(ch.sequence() % 2, 0u);
    // Torn read impossible: mid-write the reader gives up instead of mixing.
    ch.begin_write_for_test();
    DisplaySnapshot c;
    CHECK(!ch.read(&c, 4));
    ch.end_write_for_test();
    CHECK(ch.read(&c));
    CHECK(c == a);
}

TEST(pico_alive_monitor) {
    AliveMonitor m(kDisplayStallMs);
    m.reset(0, 5);
    CHECK(m.alive(100, 5));
    CHECK(m.alive(200, 6));
    CHECK(m.alive(200 + kDisplayStallMs - 1, 6));
    CHECK(!m.alive(200 + kDisplayStallMs, 6));
    CHECK(m.alive(9000, 7));
}

TEST(pico_oled_lines) {
    DisplaySnapshot s;
    char l[6][kOledMaxChars + 1];
    status_lines(s, l);
    CHECK_EQ(std::string(l[0]), std::string("H2WAKE"));
    CHECK_EQ(std::string(l[1]), std::string("UART: WAIT"));
    CHECK_EQ(std::string(l[2]), std::string("STARTING"));
    CHECK_EQ(std::string(l[3]), std::string("FAN: OFF"));
    CHECK_EQ(std::string(l[4]), std::string("TRACK: HOLD"));
    CHECK_EQ(std::string(l[5]), std::string("DROWSY: 0"));
    s.link = LinkView::Online;
    s.code = 'C';
    s.fan = true;
    s.tracking = true;
    s.count = 999999;
    status_lines(s, l);
    CHECK_EQ(std::string(l[1]), std::string("UART: ONLINE"));
    CHECK_EQ(std::string(l[2]), std::string("EYES CLOSED"));
    CHECK_EQ(std::string(l[3]), std::string("FAN: ON"));
    CHECK_EQ(std::string(l[4]), std::string("TRACK: ON"));
    CHECK_EQ(std::string(l[5]), std::string("DROWSY: 999999"));
    s.link = LinkView::Lost;
    s.code = kCodeNoSignal;
    status_lines(s, l);
    CHECK_EQ(std::string(l[1]), std::string("UART: LOST"));
    CHECK_EQ(std::string(l[2]), std::string("NO SIGNAL"));
    s.code = kCodeCalMode;
    status_lines(s, l);
    CHECK_EQ(std::string(l[2]), std::string("CAL MODE"));
    for (char c : std::string("NIOAS")) CHECK(std::strlen(display_label(c)) <= 16);
}

TEST(pico_oled_bitmap_uses_adafruit_layout) {
    // 128x64, 16 bytes per row, MSB = left pixel (Adafruit drawBitmap).
    uint8_t bmp[16 * 64] = {0};
    bmp[0] = 0x80;               // (0, 0)
    bmp[0 * 16 + 1] = 0x01;      // (15, 0)
    bmp[9 * 16 + 0] = 0x40;      // (1, 9)
    bmp[63 * 16 + 15] = 0x01;    // (127, 63)
    uint8_t fb[kOledBufferSize] = {0};
    fb_bitmap(fb, bmp, 128, 64);
    CHECK(fb_get(fb, 0, 0));
    CHECK(fb_get(fb, 15, 0));
    CHECK(fb_get(fb, 1, 9));
    CHECK(fb_get(fb, 127, 63));
    int lit = 0;
    for (int y = 0; y < 64; ++y)
        for (int x = 0; x < 128; ++x) lit += fb_get(fb, x, y);
    CHECK_EQ(lit, 4);
}

TEST(pico_oled_render_matches_font) {
    DisplaySnapshot s;
    uint8_t fb[kOledBufferSize];
    std::memset(fb, 0xAA, sizeof(fb));
    render_status(s, fb);
    // "H2WAKE" at x=0, y=0: page 0 bytes are exactly the glyph columns.
    const char* title = "H2WAKE";
    for (int i = 0; i < 6; ++i) {
        const uint8_t* glyph = &kFont8x8[(title[i] - 32) * 8];
        for (int col = 0; col < 8; ++col) CHECK_EQ(int(fb[i * 8 + col]), int(glyph[col]));
    }
    // Nothing right of the title on page 0, and pixel-level check of row 1
    // (y = 10..17 straddles pages 1 and 2).
    for (int x = 48; x < kOledWidth; ++x) CHECK_EQ(int(fb[x]), 0);
    const char* line1 = "UART: WAIT";
    for (int i = 0; i < 10; ++i) {
        const uint8_t* glyph = &kFont8x8[(line1[i] - 32) * 8];
        for (int col = 0; col < 8; ++col)
            for (int row = 0; row < 8; ++row)
                CHECK_EQ(fb_get(fb, i * 8 + col, 10 + row), ((glyph[col] >> row) & 1) != 0);
    }
    // Gap rows between lines stay dark.
    for (int x = 0; x < kOledWidth; ++x) {
        CHECK(!fb_get(fb, x, 8));
        CHECK(!fb_get(fb, x, 9));
    }
    // Text clipped at 16 characters.
    char l[6][kOledMaxChars + 1];
    s.count = 4294967295u;
    status_lines(s, l);
    CHECK(std::strlen(l[5]) <= 16u);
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
    r.ctrl.tick(10070);
    CHECK(r.pan.angle > before);
}

TEST(pico_controller_min_update_and_step_cap) {
    Rig r;
    r.ctrl.on_target(1000, 0, 0);
    r.ctrl.on_target(1000, 0, 70);
    float angle = r.pan.angle;
    r.ctrl.on_target(1000, 0, 80);
    CHECK_EQ(r.pan.angle, angle);

    Rig s;
    s.ctrl.on_target(1000, 0, 0);
    s.ctrl.on_target(1000, 0, 300);
    s.ctrl.tick(300);
    CHECK_EQ(s.pan.angle, 90.0f);
}

TEST(pico_controller_boot_ignores_targets) {
    Axis pan("pan", kPanDefaults), tilt("tilt", kTiltDefaults);
    Controller c(pan, tilt, 0);
    c.on_target(1000, 1000, 10);
    CHECK(c.state == State::Boot);
}

TEST(pico_controller_test_mode_timeout) {
    Rig r;
    r.ctrl.start_test(0, 1000);
    r.ctrl.on_target(1000, 1000, 100);
    CHECK(r.ctrl.state == State::Test);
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
    encode_calibration(pan, tilt, OledController::SSD1309, &rec);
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
    encode_calibration(pan, tilt, OledController::SSD1309, &rec);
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
    encode_calibration(pan, kTiltDefaults, OledController::SSD1309, &rec);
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

TEST(pico_calibration_oled_controller_and_v1) {
    CalRecord rec;
    encode_calibration(kPanDefaults, kTiltDefaults, OledController::SSD1306, &rec);
    CalLoad load = decode_calibration(reinterpret_cast<const uint8_t*>(&rec), sizeof(rec));
    CHECK(load.status == CalStatus::Ok);
    CHECK(load.oled == OledController::SSD1306);
    CHECK_EQ(load.version, 2u);

    // A record written by firmware 3.0.0 (version 1, no OLED field) still loads.
    CalRecordV1 v1;
    std::memset(&v1, 0, sizeof(v1));
    v1.magic = kCalMagic;
    v1.version = 1;
    v1.pan = {-1, 60, 97, 120, 1000, 2000, 0};
    v1.tilt = {1, 65, 90, 115, 1000, 2000, 0};
    v1.crc = crc32(&v1, offsetof(CalRecordV1, crc));
    uint8_t raw[sizeof(CalRecord)];
    std::memset(raw, 0xFF, sizeof(raw));  // rest of the flash page is erased
    std::memcpy(raw, &v1, sizeof(v1));
    load = decode_calibration(raw, sizeof(raw));
    CHECK(load.status == CalStatus::Ok);
    CHECK_EQ(load.version, 1u);
    CHECK_EQ(load.pan.center, 97.0f);
    CHECK_EQ(load.pan.direction, -1.0f);
    CHECK(load.oled == OledController::SSD1309);

    // Unknown controller value: default, reported.
    encode_calibration(kPanDefaults, kTiltDefaults, OledController::SSD1309, &rec);
    rec.oled_controller = 7;
    rec.crc = crc32(&rec, offsetof(CalRecord, crc));
    load = decode_calibration(reinterpret_cast<const uint8_t*>(&rec), sizeof(rec));
    CHECK(load.status == CalStatus::Ok);
    CHECK(load.oled == OledController::SSD1309);
    CHECK(std::string(load.errors).find("oled") != std::string::npos);
}

// ---------------------------------------------------------------- wraparound

TEST(pico_ticks_wraparound) {
    CHECK_EQ(ticks_diff(5u, 0xFFFFFFFBu), 10);
    CHECK_EQ(ticks_diff(0xFFFFFFFBu, 5u), -10);
    CHECK_EQ(ticks_add(0xFFFFFFFFu, 2), 1u);
    // The same scenarios with the clock crossing 0xFFFFFFFF mid-test.
    tracking_hold_return_idle(0xFFFFFFFFu - 1000);
    AliveMonitor m(kDisplayStallMs);
    m.reset(0xFFFFFFFFu - 10, 1);
    CHECK(m.alive(100, 1));
    CHECK(!m.alive(kDisplayStallMs, 1));
    Rig r(0xFFFFFFFFu - 100);
    r.ctrl.start_test(0xFFFFFFFFu - 100, 1000);
    r.ctrl.tick(800);
    CHECK(r.ctrl.state == State::Test);
    r.ctrl.tick(900);
    CHECK(r.ctrl.state == State::Hold);
}
