// Whole Pico firmware loop against a fake RP2040: core0 (UART H packets,
// fan, servos, commands, watchdog, flash) plus an emulated core1 OLED task
// on a fake I2C panel.
#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "../pico/test_support/fake_hal.hpp"
#include "check.hpp"
#include "core.hpp"
#include "oled.hpp"

using namespace h2wake;
using namespace h2wake::pico;
using h2wake::pico::testing::FakeHal;
using h2wake::pico::testing::run_loop;
using h2wake::pico::testing::ServoEvent;

namespace {

const int kOn = kFanActiveLevel;
const int kOff = 1 - kFanActiveLevel;

int count_prefix(const std::vector<std::string>& lines, const char* prefix) {
    int n = 0;
    for (auto& l : lines)
        if (l.rfind(prefix, 0) == 0) ++n;
    return n;
}

bool contains(const std::vector<std::string>& lines, const std::string& text) {
    return std::find(lines.begin(), lines.end(), text) != lines.end();
}

std::string find_prefix(const std::vector<std::string>& lines, const char* prefix) {
    for (auto& l : lines)
        if (l.rfind(prefix, 0) == 0) return l;
    return "";
}

std::string stat_field(FakeHal& hal, Firmware& fw, const char* key) {
    hal.uart_tx.clear();
    hal.send("S");
    run_loop(fw, hal, 4);
    std::string stat = find_prefix(hal.uart_lines(), "STAT ");
    char v[32] = {0};
    if (!proto::field(stat.c_str(), key, v, sizeof(v))) return "<missing>";
    return v;
}

std::vector<ServoEvent> attaches(const FakeHal& hal) {
    std::vector<ServoEvent> out;
    for (auto& e : hal.servo)
        if (e.kind == ServoEvent::Attach) out.push_back(e);
    return out;
}

uint32_t last_pulse(const FakeHal& hal, int gpio) {
    uint32_t p = 0;
    for (auto& e : hal.servo)
        if (e.gpio == gpio && e.kind != ServoEvent::Detach) p = e.pulse_us;
    return p;
}

// The Pi streams a state every 70 ms (like pico_tracking.py).
void stream(FakeHal& hal, Firmware& fw, const char* payload, uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += 70) {
        hal.send(payload);
        run_loop(fw, hal, 70);
    }
}

std::vector<uint8_t> expected_screen(LinkView link, char code, bool fan, bool tracking, uint32_t count) {
    DisplaySnapshot s;
    s.link = link;
    s.code = code;
    s.fan = fan;
    s.tracking = tracking;
    s.count = count;
    std::vector<uint8_t> fb(kOledBufferSize);
    render_status(s, fb.data());
    return fb;
}

}  // namespace

// ------------------------------------------------------------------ boot

TEST(pico_fw_fan_off_before_anything_else) {
    FakeHal hal;
    Firmware fw(hal);
    CHECK(!hal.calls.empty());
    CHECK_EQ(hal.calls.front(), std::string("fan_init_off"));
    CHECK(!hal.fan_history.empty());
    CHECK_EQ(hal.fan_history.front(), kOff);
    auto lines = hal.uart_lines();
    CHECK(!lines.empty());
    CHECK(lines[0].rfind("LOG H2WAKE Pico firmware 4.0.0 (protocol 4", 0) == 0);
}

TEST(pico_fw_boot_attaches_one_servo_at_a_time_at_center) {
    FakeHal hal;
    uint32_t t0 = hal.now_;
    Firmware fw(hal);
    CHECK(fw.controller().state == State::Boot);
    fw.start();
    auto a = attaches(hal);
    CHECK_EQ(a.size(), 2u);
    if (a.size() == 2) {
        CHECK_EQ(a[0].gpio, 14);
        CHECK_EQ(a[1].gpio, 15);
        CHECK_EQ(a[0].pulse_us, 1500u);
        CHECK_EQ(a[1].pulse_us, 1500u);
        CHECK(ticks_diff(a[0].at_ms, t0) >= static_cast<int32_t>(kBootDelayMs));
        CHECK(ticks_diff(a[1].at_ms, a[0].at_ms) >= static_cast<int32_t>(kAttachGapMs));
    }
    CHECK_EQ(hal.watchdog_ms, kWatchdogMs);
    CHECK(hal.feeds > 0);
    CHECK(fw.controller().state == State::Idle);
    CHECK_EQ(hal.fan_pin, kOff);
    CHECK(contains(hal.uart_lines(), "LOG servos attached at center; ready"));
}

TEST(pico_fw_defaults_match_main) {
    // pico/main.py + servo_axis.py on main: limits, pulse range, dead zone, speed.
    CHECK_EQ(kPanDefaults.min, 60.0f);
    CHECK_EQ(kPanDefaults.center, 90.0f);
    CHECK_EQ(kPanDefaults.max, 120.0f);
    CHECK_EQ(kTiltDefaults.min, 65.0f);
    CHECK_EQ(kTiltDefaults.center, 90.0f);
    CHECK_EQ(kTiltDefaults.max, 115.0f);
    CHECK_EQ(kPanDefaults.pulse_0_us, 1000.0f);
    CHECK_EQ(kPanDefaults.pulse_180_us, 2000.0f);
    CHECK_EQ(kTiltDefaults.pulse_0_us, 1000.0f);
    CHECK_EQ(kTiltDefaults.pulse_180_us, 2000.0f);
    CHECK_EQ(kPanDefaults.gpio, 14);
    CHECK_EQ(kTiltDefaults.gpio, 15);
    CHECK_EQ(kDeadZone, 90);
    CHECK_EQ(kMaxSpeedDps, 180.0f);  // main (Python) used 28; raised for the real build
    CHECK_EQ(kControlMs, 20);
    CHECK_EQ(kLinkTimeoutMs, 1200);
    CHECK_EQ(kFanGpio, 17);
    CHECK_EQ(kFanActiveLevel, 1);
    CHECK(kOledDefaultController == OledController::SSD1309);
    CHECK_EQ(kOledSdaGpio, 4);
    CHECK_EQ(kOledSclGpio, 5);
    CHECK_EQ(kOledI2cHz, 100000u);
}

TEST(pico_fw_no_tracking_or_fan_during_boot) {
    FakeHal hal;
    Firmware fw(hal);
    hal.send("H D 800 0 1");
    run_loop(fw, hal, 100);
    CHECK(attaches(hal).empty());
    CHECK_EQ(fw.controller().pan.angle, 90.0f);
    CHECK_EQ(hal.fan_pin, kOff);  // Boot state: fan stays off
}

// ------------------------------------------------------------------ packets

TEST(pico_fw_tracking_over_uart_framed) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    stream(hal, fw, "H A 800 0 0", 700);
    CHECK(fw.controller().pan.angle > 90);
    CHECK_EQ(fw.controller().tilt.angle, 90.0f);
    CHECK(last_pulse(hal, 14) > 1500u);
    CHECK_EQ(last_pulse(hal, 15), 1500u);
    CHECK(fw.controller().state == State::Tracking);
    CHECK(contains(hal.uart_lines(), "LOG link up"));
    CHECK_EQ(fw.stats().unframed, 0u);
    CHECK(fw.stats().packets >= 9u);
}

TEST(pico_fw_legacy_packets_rejected) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    hal.send_raw("\nH D 0 0 4\n");
    run_loop(fw, hal, 50);
    CHECK(!fw.fan_on());
    CHECK_EQ(fw.stats().rx_bad, 1u);
}

TEST(pico_fw_bad_packets_rejected) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    hal.uart_tx.clear();
    uint32_t bad_before = fw.stats().rx_bad;
    hal.send("H D 1001 0 1");      // x out of range
    hal.send("H N 120 -45 1");     // N must carry 2000 2000
    hal.send("H Q 0 0 1");         // unknown code
    hal.send("H D 0 0 -1");        // negative count
    hal.send("T 800 0");           // protocol 2 target: dropped
    hal.send("N");                 // protocol 2 keep-alive: dropped
    char cs[3];
    std::snprintf(cs, sizeof(cs), "%02X", proto::checksum("H D 0 0 1", 9) ^ 1);
    hal.send_raw(std::string("\nH D 0 0 1*") + cs + "\n");  // bad checksum
    hal.send_raw(std::string("\x00\xff\xfeH D 0 0 1\n", 13));
    run_loop(fw, hal, 20);
    CHECK(fw.stats().rx_bad >= bad_before + 7);
    CHECK(fw.uart_dropped() >= 1u);
    CHECK_EQ(hal.fan_pin, kOff);
    CHECK_EQ(fw.controller().pan.angle, 90.0f);
    CHECK_EQ(count_prefix(hal.uart_lines(), "ERR"), 0);  // dropped silently, no replies
    CHECK_EQ(fw.stats().packets, 0u);
}

TEST(pico_fw_partial_packet_split_across_reads) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    char out[64];
    size_t n = proto::frame("P", out, sizeof(out), true);
    hal.send_raw(std::string(out, 2));
    run_loop(fw, hal, 10);
    hal.send_raw(std::string(out + 2, n - 2));
    hal.uart_tx.clear();
    run_loop(fw, hal, 10);
    CHECK_EQ(count_prefix(hal.uart_lines(), "PONG"), 1);
    // A line cut off and resumed >50 ms later is dropped, the next one works.
    hal.send_raw("H D 9");
    run_loop(fw, hal, 200);
    hal.send_raw("00 0 1\n");
    hal.send("P");
    hal.uart_tx.clear();
    run_loop(fw, hal, 10);
    CHECK_EQ(count_prefix(hal.uart_lines(), "PONG"), 1);
    CHECK_EQ(fw.controller().pan.angle, 90.0f);
    CHECK_EQ(hal.fan_pin, kOff);
}

TEST(pico_fw_ping_and_status_replies) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    run_loop(fw, hal, 200);  // core1 finds the OLED
    hal.uart_tx.clear();
    hal.send("P");
    hal.send("S");
    run_loop(fw, hal, 10);
    auto lines = hal.uart_lines();
    CHECK(contains(lines, "PONG fw=4.0.0 proto=4 state=IDLE"));
    std::string stat = find_prefix(lines, "STAT ");
    CHECK(stat.rfind("STAT fw=4.0.0 state=IDLE link=1 host=- count=0 pan=90.0 tilt=90.0 fan=0 ", 0) == 0);
    char v[32];
    CHECK(proto::field(stat.c_str(), "oled", v, sizeof(v)) && std::string(v) == "SSD1309@3C");
    CHECK(proto::field(stat.c_str(), "core1", v, sizeof(v)) && std::string(v) == "1");
    CHECK(proto::field(stat.c_str(), "uart_reinit", v, sizeof(v)) && std::string(v) == "0");
    CHECK_EQ(count_prefix(lines, "<bad>"), 0);
    stream(hal, fw, "H D 0 0 12", 140);
    CHECK_EQ(stat_field(hal, fw, "host"), std::string("D"));
    CHECK_EQ(stat_field(hal, fw, "count"), std::string("12"));
    CHECK_EQ(stat_field(hal, fw, "fan"), std::string("1"));
}

TEST(pico_fw_usb_console_same_commands) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    hal.usb_tx.clear();
    hal.uart_tx.clear();
    hal.usb_type("ping\r\nstatus\n");
    char framed[32];
    proto::frame("P", framed, sizeof(framed), true);  // pico_cli.py over /dev/ttyACM0
    hal.usb_type(framed);
    hal.usb_type("show\n");
    run_loop(fw, hal, 10);
    auto lines = hal.usb_lines();
    CHECK_EQ(count_prefix(lines, "PONG fw=4.0.0 proto=4"), 2);
    CHECK_EQ(count_prefix(lines, "STAT "), 1);
    std::string show = find_prefix(lines, "OK pan=");
    CHECK(show.rfind("OK pan={'gpio': 14, 'direction': 1, 'min': 60.0, 'center': 90.0, 'max': 120.0, "
                     "'pulse_0_us': 1000.0, 'pulse_180_us': 2000.0, 'trim_us': 0.0} "
                     "tilt={'gpio': 15, 'direction': 1, 'min': 65.0, 'center': 90.0, 'max': 115.0, "
                     "'pulse_0_us': 1000.0, 'pulse_180_us': 2000.0, 'trim_us': 0.0} oled=",
                     0) == 0);
    CHECK(show.find("controller=SSD1309") != std::string::npos);
    // USB commands do not count as Pi link traffic, and replies stay on USB.
    CHECK(!fw.controller().link_up);
    CHECK_EQ(count_prefix(hal.uart_lines(), "PONG"), 0);
}

// ------------------------------------------------------------------ fan

TEST(pico_fw_fan_follows_drowsy_state) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    stream(hal, fw, "H A 0 0 0", 210);
    CHECK_EQ(hal.fan_pin, kOff);
    hal.send("H D 0 0 1");
    run_loop(fw, hal, 4);
    CHECK_EQ(hal.fan_pin, kOn);  // immediately on D
    stream(hal, fw, "H D 0 0 1", 1000);
    CHECK_EQ(hal.fan_pin, kOn);
    hal.send("H A 0 0 1");
    run_loop(fw, hal, 4);
    CHECK_EQ(hal.fan_pin, kOff);  // immediately off on any other code
    for (const char* other : {"H C 0 0 1", "H O 0 0 1", "H I 0 0 1", "H N 2000 2000 1", "H S 2000 2000 1"}) {
        hal.send("H D 0 0 1");
        run_loop(fw, hal, 4);
        CHECK_EQ(hal.fan_pin, kOn);
        hal.send(other);
        run_loop(fw, hal, 4);
        CHECK_EQ(hal.fan_pin, kOff);
    }
    auto lines = hal.uart_lines();
    CHECK(contains(lines, "LOG fan ON"));
    CHECK(contains(lines, "LOG fan OFF"));
}

TEST(pico_fw_silence_turns_fan_off_and_link_lost) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    stream(hal, fw, "H D 300 0 5", 700);
    CHECK_EQ(hal.fan_pin, kOn);
    uint32_t last = hal.now_;
    // Pi goes silent: fan must be off by 1200 ms after the last packet.
    uint32_t off_at = 0;
    for (int i = 0; i < 1000 && !off_at; ++i) {
        run_loop(fw, hal, 2);
        if (hal.fan_pin == kOff) off_at = hal.now_;
    }
    CHECK(off_at != 0);
    CHECK(ticks_diff(off_at, last) <= kLinkTimeoutMs + 70 + 4);
    CHECK(ticks_diff(off_at, last) >= kLinkTimeoutMs - 70);
    run_loop(fw, hal, 300);
    CHECK(!fw.controller().link_up);
    CHECK(contains(hal.uart_lines(), "LOG link lost"));
    // OLED: LOST / NO SIGNAL / FAN OFF / HOLD, count kept.
    CHECK(hal.oled_bus.screen == expected_screen(LinkView::Lost, kCodeNoSignal, false, false, 5));
}

TEST(pico_fw_uart_failure_turns_fan_off) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    stream(hal, fw, "H D 0 0 1", 300);
    CHECK_EQ(hal.fan_pin, kOn);
    hal.fail_reads = 1000000;  // UART broken from now on
    run_loop(fw, hal, kLinkTimeoutMs + 100);
    CHECK_EQ(hal.fan_pin, kOff);
    CHECK(fw.stats().uart_reinit > 0);
}

TEST(pico_fw_uart_errors_reinit_once) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    hal.fail_reads = 3;
    run_loop(fw, hal, 30);
    CHECK_EQ(hal.uart_reinits, 1);
    CHECK_EQ(fw.stats().uart_reinit, 1u);
    CHECK(contains(hal.uart_lines(), "LOG UART re-initialised"));
    hal.fail_reads = 2;  // two errors then a good read: no reinit
    run_loop(fw, hal, 30);
    CHECK_EQ(hal.uart_reinits, 1);
}

TEST(pico_fw_calibration_mode_turns_fan_off) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    stream(hal, fw, "H D 0 0 1", 300);
    CHECK_EQ(hal.fan_pin, kOn);
    hal.send("X cal");
    run_loop(fw, hal, 10);
    CHECK(fw.controller().state == State::Test);
    stream(hal, fw, "H D 0 0 1", 500);
    CHECK_EQ(hal.fan_pin, kOff);  // drowsy packets ignored in calibration
    hal.send("X fan 2");
    run_loop(fw, hal, 10);
    CHECK_EQ(hal.fan_pin, kOn);  // explicit test still works
    run_loop(fw, hal, 2100);
    CHECK_EQ(hal.fan_pin, kOff);
    CHECK(hal.oled_bus.screen == expected_screen(LinkView::Lost, kCodeCalMode, false, false, 1));
    hal.send("X end");
    stream(hal, fw, "H D 0 0 1", 140);
    CHECK_EQ(hal.fan_pin, kOn);
}

TEST(pico_fw_fan_test_command_is_bounded) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    hal.uart_tx.clear();
    hal.send("X fan 100");
    run_loop(fw, hal, 50);
    CHECK_EQ(hal.fan_pin, kOn);
    CHECK(contains(hal.uart_lines(), "OK fan forced on for 5.0s (max 5s)"));
    run_loop(fw, hal, kFanTestMaxMs);
    CHECK_EQ(hal.fan_pin, kOff);
    hal.send("X fan 3");
    run_loop(fw, hal, 10);
    CHECK_EQ(hal.fan_pin, kOn);
    hal.send("X fan 0");  // cancels
    run_loop(fw, hal, 10);
    CHECK_EQ(hal.fan_pin, kOff);
}

// ------------------------------------------------------------------ servos

TEST(pico_fw_link_lost_hold_return_and_resume) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    stream(hal, fw, "H A 800 0 0", 350);
    float moved = fw.controller().pan.angle;
    CHECK(moved > 90);
    run_loop(fw, hal, 2000);  // Pi silent
    CHECK(!fw.controller().link_up);
    CHECK(fw.controller().state == State::Hold);
    CHECK(fw.controller().pan.angle >= moved);
    CHECK(fw.controller().pan.angle - moved <= kMaxSpeedDps * kDriveFreshMs / 1000.f + .01f);
    run_loop(fw, hal, kReturnAfterMs + 3000);
    CHECK(fw.controller().state == State::Idle);
    CHECK_EQ(fw.controller().pan.angle, 90.0f);
    stream(hal, fw, "H N 2000 2000 0", 140);
    CHECK(fw.controller().link_up);
    CHECK(fw.controller().state == State::Idle);  // no face: does not move
    float before = fw.controller().pan.angle;
    hal.send("H A 800 0 0");
    run_loop(fw, hal, 10);
    CHECK_EQ(fw.controller().pan.angle, before);  // resume without a jump
}

TEST(pico_fw_no_face_holds_then_returns) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    stream(hal, fw, "H A -800 600 0", 350);
    float pan = fw.controller().pan.angle, tilt = fw.controller().tilt.angle;
    CHECK(pan < 90);
    CHECK(tilt > 90);
    stream(hal, fw, "H N 2000 2000 0", 1000);
    CHECK(fw.controller().state == State::Hold);
    CHECK(fw.controller().link_up);
    CHECK_EQ(fw.controller().pan.angle, pan);
    CHECK(contains(hal.uart_lines(), "LOG state TRACKING -> HOLD no face"));
    stream(hal, fw, "H N 2000 2000 0", kReturnAfterMs + 3000);
    CHECK(fw.controller().state == State::Idle);
    CHECK_EQ(fw.controller().pan.angle, 90.0f);
    CHECK_EQ(fw.controller().tilt.angle, 90.0f);
}

TEST(pico_fw_bad_commands_do_not_crash) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    hal.uart_tx.clear();
    const char* bad[] = {"X pan nan",        "X pan",           "X set pan gpio 3", "X set pan min 200",
                         "X sweep roll",     "X us pan 1500",   "X bogus",          "X fan inf",
                         "X set pan",        "X set roll min 1", "X set pan bogus 1", "X us",
                         "X ",               "X set pan center nan", "X a b c d e f g h i j", "X oled ssd9999",
                         "X oled ssd13090"};
    for (const char* p : bad) hal.send(p);
    run_loop(fw, hal, 50);
    auto replies = hal.uart_lines();
    CHECK_EQ(count_prefix(replies, "ERR"), static_cast<int>(sizeof(bad) / sizeof(bad[0])));
    CHECK_EQ(fw.controller().pan.gpio(), 14);
    CHECK_EQ(fw.controller().pan.minimum(), 60.0f);
    CHECK_EQ(fw.controller().pan.center(), 90.0f);
    CHECK(fw.oled_controller() == OledController::SSD1309);
    // Garbage bytes of every value: never crashes, never replies OK, fan stays off.
    hal.uart_tx.clear();
    std::string noise;
    for (int i = 0; i < 4096; ++i) noise.push_back(static_cast<char>((i * 131 + 7) & 0xFF));
    hal.send_raw(noise);
    run_loop(fw, hal, 50);
    CHECK_EQ(count_prefix(hal.uart_lines(), "OK"), 0);
    CHECK_EQ(hal.fan_pin, kOff);
    hal.send("P");
    run_loop(fw, hal, 10);
    CHECK_EQ(count_prefix(hal.uart_lines(), "PONG"), 1);
}

TEST(pico_fw_calibration_commands_and_flash) {
    FakeHal hal;
    {
        Firmware fw(hal);
        fw.start();
        hal.uart_tx.clear();
        for (const char* p : {"X cal", "X set pan center 95", "X set tilt direction -1", "X oled SSD1306", "X save"})
            hal.send(p);
        run_loop(fw, hal, 20);
        auto lines = hal.uart_lines();
        CHECK(contains(lines, "OK test mode (tracking paused). 'end' to resume"));
        CHECK(contains(lines, "OK pan.center=95.0 (run 'save' to keep)"));
        CHECK(contains(lines, "OK oled controller SSD1306 (run 'save' to keep)"));
        CHECK(contains(lines, "OK saved to flash"));
        CHECK_EQ(hal.flash_writes, 1);
        CHECK(fw.controller().state == State::Test);
        run_loop(fw, hal, 70000);  // cal mode lasts 10 minutes, test mode 60 s
        CHECK(fw.controller().state == State::Test);
    }
    {
        FakeHal hal2;  // "reboot": a new firmware object reads the record back
        hal2.flash = hal.flash;
        Firmware fw2(hal2);
        CHECK_EQ(fw2.controller().pan.center(), 95.0f);
        CHECK_EQ(fw2.controller().pan.angle, 95.0f);
        CHECK_EQ(fw2.controller().tilt.direction(), -1);
        CHECK(fw2.oled_controller() == OledController::SSD1306);
        fw2.start();
        CHECK_EQ(attaches(hal2)[0].pulse_us, 1528u);  // 1000 + 1000*95/180
        run_loop(fw2, hal2, 300);
        CHECK(hal2.oled_bus.has_command_pair(0x8D, 0x14));  // SSD1306 charge pump
        CHECK_EQ(stat_field(hal2, fw2, "oled"), std::string("SSD1306@3C"));
        hal2.send("X reset-cal");
        run_loop(fw2, hal2, 10);
        CHECK_EQ(fw2.controller().pan.center(), 90.0f);
        CHECK(fw2.oled_controller() == OledController::SSD1309);
        FakeHal hal3;
        hal3.flash = hal2.flash;
        Firmware fw3(hal3);
        CHECK_EQ(fw3.controller().pan.center(), 90.0f);
    }
}

TEST(pico_fw_loads_v1_calibration_record) {
    FakeHal hal;
    CalRecordV1 v1;
    std::memset(&v1, 0, sizeof(v1));
    v1.magic = kCalMagic;
    v1.version = 1;
    v1.pan = {1, 62, 92, 118, 1000, 2000, 10};
    v1.tilt = {-1, 65, 90, 115, 1000, 2000, 0};
    v1.crc = crc32(&v1, offsetof(CalRecordV1, crc));
    std::memcpy(hal.flash.data(), &v1, sizeof(v1));
    Firmware fw(hal);
    CHECK_EQ(fw.controller().pan.center(), 92.0f);
    CHECK_EQ(fw.controller().pan.minimum(), 62.0f);
    CHECK_EQ(fw.controller().tilt.direction(), -1);
    CHECK(fw.oled_controller() == OledController::SSD1309);
    CHECK_EQ(count_prefix(hal.uart_lines(), "LOG calibration record unreadable"), 0);
}

TEST(pico_fw_corrupt_flash_uses_defaults_and_logs) {
    FakeHal hal;
    CalRecord rec;
    AxisConfig pan = kPanDefaults;
    pan.center = 100;
    encode_calibration(pan, kTiltDefaults, OledController::SSD1306, &rec);
    rec.crc ^= 1;
    std::memcpy(hal.flash.data(), &rec, sizeof(rec));
    Firmware fw(hal);
    CHECK_EQ(fw.controller().pan.center(), 90.0f);
    CHECK(fw.oled_controller() == OledController::SSD1309);
    CHECK(contains(hal.uart_lines(), "LOG calibration record unreadable (CRC/version); using defaults"));
}

TEST(pico_fw_flash_write_failure_reported) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    hal.flash_fail = true;
    hal.uart_tx.clear();
    hal.send("X save");
    run_loop(fw, hal, 10);
    CHECK(contains(hal.uart_lines(), "ERR flash write failed"));
}

TEST(pico_fw_move_commands_and_sweep) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    hal.uart_tx.clear();
    hal.send("X pan 200");
    run_loop(fw, hal, 10);
    CHECK(contains(hal.uart_lines(), "OK pan -> 120.0 (limits 60..120)"));
    CHECK(fw.controller().state == State::Test);
    run_loop(fw, hal, 1000);
    float a = fw.controller().pan.angle;
    CHECK(a > 90 && a < 120);  // slewing at 15 deg/s, no jump
    run_loop(fw, hal, 2000);
    CHECK_EQ(fw.controller().pan.angle, 120.0f);
    CHECK_EQ(last_pulse(hal, 14), 1667u);
    hal.send("H A -1000 0 0");  // tracking ignored in test mode
    run_loop(fw, hal, 100);
    CHECK_EQ(fw.controller().pan.angle, 120.0f);
    hal.uart_tx.clear();
    hal.send("X sweep tilt");
    run_loop(fw, hal, 10);
    CHECK(contains(hal.uart_lines(), "OK sweeping tilt 65 -> 115 -> 90"));
    run_loop(fw, hal, 12000);
    CHECK_EQ(fw.controller().tilt.angle, 90.0f);
    hal.send("X us pan 3000");  // raw pulse, clamped
    run_loop(fw, hal, 10);
    CHECK_EQ(last_pulse(hal, 14), 2500u);
    hal.send("X center");
    hal.send("X end");
    run_loop(fw, hal, 10);
    CHECK(fw.controller().state == State::Hold);
    run_loop(fw, hal, kTestTimeoutMs + 1000);
    CHECK(fw.controller().state == State::Idle);
}

// ------------------------------------------------------------------ OLED (core1)

TEST(pico_fw_oled_shows_state_and_count) {
    FakeHal hal;
    Firmware fw(hal);
    CHECK(hal.oled_bus.screen.empty() || hal.oled_bus.screen ==
          expected_screen(LinkView::Wait, kCodeStarting, false, false, 0));
    fw.start();
    CHECK(hal.oled_task.ready());
    CHECK(hal.oled_bus.screen == expected_screen(LinkView::Wait, kCodeStarting, false, false, 0));
    stream(hal, fw, "H D 800 0 3", 420);
    CHECK(hal.oled_bus.screen == expected_screen(LinkView::Online, 'D', true, true, 3));
    char lines[6][kOledMaxChars + 1];
    DisplaySnapshot s = fw.snapshot(hal.now_);
    status_lines(s, lines);
    CHECK_EQ(std::string(lines[5]), std::string("DROWSY: 3"));
    stream(hal, fw, "H A 0 0 4", 420);
    CHECK(hal.oled_bus.screen == expected_screen(LinkView::Online, 'A', false, true, 4));
    // Default init sequence (SSD1309: no charge pump), display on at the end.
    CHECK(!hal.oled_bus.has_command_pair(0x8D, 0x14));
    CHECK(hal.oled_bus.has_command_pair(0xA8, 0x3F));
    CHECK(std::find(hal.oled_bus.commands.begin(), hal.oled_bus.commands.end(), 0xAF) != hal.oled_bus.commands.end());
}

TEST(pico_fw_oled_refreshes_only_on_change) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    stream(hal, fw, "H A 0 0 1", 500);
    int frames = hal.oled_bus.frames;
    int publishes = hal.publishes;
    stream(hal, fw, "H A 0 0 1", 2000);  // nothing changes on the panel
    CHECK_EQ(hal.oled_bus.frames, frames);
    CHECK_EQ(hal.publishes, publishes);
    hal.send("H A 0 0 2");
    run_loop(fw, hal, 300);
    CHECK_EQ(hal.oled_bus.frames, frames + 1);
}

TEST(pico_fw_oled_missing_does_not_affect_core0) {
    FakeHal hal;
    hal.oled_bus.present = false;
    Firmware fw(hal);
    fw.start();
    stream(hal, fw, "H D 800 0 2", 700);
    CHECK_EQ(hal.fan_pin, kOn);
    CHECK(fw.controller().pan.angle > 90);
    CHECK(!fw.display_stalled());  // core1 keeps running, just no panel
    CHECK_EQ(stat_field(hal, fw, "oled"), std::string("none"));
    uint32_t attempts = hal.oled_task.init_attempts();
    CHECK(attempts >= 2 && attempts <= 4);  // retried about once per second (boot ~2.6 s)
    hal.oled_bus.present = true;  // plugged in later
    run_loop(fw, hal, 1200);
    CHECK(hal.oled_task.ready());
    CHECK_EQ(stat_field(hal, fw, "oled"), std::string("SSD1309@3C"));
}

TEST(pico_fw_oled_i2c_error_recovers) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    CHECK(hal.oled_task.ready());
    hal.oled_bus.fail_writes = 5;
    hal.send("H A 0 0 9");
    run_loop(fw, hal, 300);
    CHECK(!hal.oled_task.ready());
    run_loop(fw, hal, 3500);  // failed writes eat two more 1 s retries
    CHECK(hal.oled_task.ready());
    CHECK(hal.oled_bus.screen == expected_screen(LinkView::Lost, kCodeNoSignal, false, false, 9));
}

TEST(pico_fw_oled_address_3d_and_switch_controller) {
    FakeHal hal;
    hal.oled_bus.device_address = 0x3D;
    Firmware fw(hal);
    fw.start();
    CHECK_EQ(stat_field(hal, fw, "oled"), std::string("SSD1309@3D"));
    hal.uart_tx.clear();
    hal.send("X oled ssd1306");
    run_loop(fw, hal, 300);
    CHECK(contains(hal.uart_lines(), "OK oled controller SSD1306 (run 'save' to keep)"));
    CHECK(hal.oled_bus.has_command_pair(0x8D, 0x14));  // re-initialised with charge pump
    CHECK_EQ(stat_field(hal, fw, "oled"), std::string("SSD1306@3D"));
    hal.uart_tx.clear();
    hal.send("X oled");
    run_loop(fw, hal, 10);
    CHECK(contains(hal.uart_lines(), "OK oled=SSD1306@3D controller=SSD1306"));
}

// ------------------------------------------------------------------ watchdog, faults

TEST(pico_fw_watchdog_fed_by_core0_display_stall_only_logged) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    stream(hal, fw, "H D 800 0 1", 300);
    CHECK_EQ(hal.fan_pin, kOn);
    hal.core1_stalled = true;  // display core dies
    stream(hal, fw, "H D 800 0 1", kDisplayStallMs + 1000);
    CHECK(fw.display_stalled());
    CHECK(ticks_diff(hal.now_, hal.last_feed_ms) < 10);  // still fed: no reset
    CHECK_EQ(hal.fan_pin, kOn);                         // control unaffected
    CHECK(fw.controller().pan.angle > 90);
    CHECK_EQ(hal.resets, 0);
    CHECK_EQ(count_prefix(hal.uart_lines(), "LOG display core stalled"), 1);
    CHECK_EQ(stat_field(hal, fw, "core1"), std::string("0"));
    hal.core1_stalled = false;
    run_loop(fw, hal, 300);
    CHECK(!fw.display_stalled());
    CHECK_EQ(stat_field(hal, fw, "core1"), std::string("1"));
}

TEST(pico_fw_watchdog_reboot_logged) {
    FakeHal hal;
    hal.watchdog_reboot_flag = true;
    Firmware fw(hal);
    CHECK(contains(hal.uart_lines(), "LOG previous reset was caused by the watchdog"));
}

TEST(pico_fw_bootsel_command) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    stream(hal, fw, "H D 0 0 1", 140);
    CHECK_EQ(hal.fan_pin, kOn);
    hal.uart_tx.clear();
    hal.send("X bootsel");
    run_loop(fw, hal, 10);
    CHECK_EQ(count_prefix(hal.uart_lines(), "OK rebooting into BOOTSEL"), 1);
    CHECK_EQ(hal.bootsel, 1);
    CHECK_EQ(hal.fan_pin, kOff);
    CHECK(!fw.attached(0));
    CHECK(!fw.attached(1));
}

TEST(pico_fw_safe_shutdown_is_permanent) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    stream(hal, fw, "H D 0 0 1", 140);
    CHECK_EQ(hal.fan_pin, kOn);
    fw.safe_shutdown();
    CHECK_EQ(hal.fan_pin, kOff);
    CHECK(!fw.attached(0));
    hal.send("H D 0 0 1");
    hal.send("X fan 3");
    run_loop(fw, hal, 20);
    CHECK_EQ(hal.fan_pin, kOff);
}

TEST(pico_fw_runs_across_tick_wraparound) {
    FakeHal hal(0xFFFFFFFFu - 2500);  // wraps during the boot/attach phase
    Firmware fw(hal);
    fw.start();
    CHECK_EQ(attaches(hal).size(), 2u);
    CHECK(fw.controller().state == State::Idle);
    stream(hal, fw, "H D 800 0 1", 700);
    CHECK(fw.controller().pan.angle > 90);
    CHECK_EQ(hal.fan_pin, kOn);
    run_loop(fw, hal, 1300);
    CHECK_EQ(hal.fan_pin, kOff);
    run_loop(fw, hal, kReturnAfterMs + 3000);
    CHECK(fw.controller().state == State::Idle);
    CHECK(std::atoi(stat_field(hal, fw, "up").c_str()) < 100);
    CHECK(hal.oled_task.ready());
}

TEST(fixed_rate_equivalence_with_jitter_and_expiry) {
    float reference = 0;
    for (int dt : {50, 100, 200}) {
        FakeHal hal;
        Firmware fw(hal);
        fw.start();
        for (int t = 0; t < 800; t += dt) {
            hal.send("H A 220 0 0");  // ~30 deg/s demand: stays inside the 120 deg limit
            run_loop(fw, hal, dt);
        }
        fw.loop_once();
        auto& axis = fw.controller().pan;
        std::printf("period=%d ms pan=%.3f\n", dt, axis.angle);
        if (!reference) reference = axis.angle;
        CHECK_NEAR(axis.angle, reference, .001);
        CHECK(axis.angle > 110 && axis.angle < 119);
        run_loop(fw, hal, 250);
        float held = axis.angle;
        run_loop(fw, hal, 600);
        CHECK_EQ(axis.angle, held);
    }
}

TEST(crc_sequence_duplicate_timeout_wrap_and_restart) {
    CHECK_EQ(proto::crc16("123456789", 9), 0x29b1);
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    auto push = [&](const char* p, uint16_t seq, bool corrupt = false) {
        char out[64];
        size_t n = proto::state_frame(p, seq, out, sizeof(out));
        if (corrupt) out[3] = 'A';
        hal.send_raw(std::string(out, n));
        run_loop(fw, hal, 10);
    };
    push("H D 0 0 1", 65535);
    CHECK(fw.fan_on());
    push("H D 0 0 1", 0);
    push("H A 0 0 1", 65535);
    push("H D 0 0 1", 1, true);
    CHECK(fw.fan_on());
    CHECK_EQ(fw.stats().packets, 2u);
    run_loop(fw, hal, 900);
    push("H D 0 0 1", 0);
    run_loop(fw, hal, 300);
    CHECK(!fw.fan_on());
    CHECK_EQ(fw.stats().rx_bad, 3u);
    CHECK_EQ(fw.snapshot(hal.now_).bad, 3u);
    push("H A 0 0 0", 0);
    CHECK_EQ(fw.stats().packets, 3u);
}
