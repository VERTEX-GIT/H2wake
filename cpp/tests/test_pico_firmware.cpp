// Whole Pico firmware loop against a fake RP2040 (port of the
// FirmwareHardwareTest part of tests/test_pico_firmware.py, plus the
// dual-core specifics: fan on emulated core1, watchdog gated on core1).
#include <algorithm>
#include <cstring>
#include <string>
#include <vector>

#include "check.hpp"
#include "core.hpp"
#include "../pico/test_support/fake_hal.hpp"

using namespace h2wake;
using namespace h2wake::pico;
using h2wake::pico::testing::FakeHal;
using h2wake::pico::testing::run_loop;
using h2wake::pico::testing::ServoEvent;

namespace {

int count_prefix(const std::vector<std::string>& lines, const char* prefix) {
    int n = 0;
    for (auto& l : lines)
        if (l.rfind(prefix, 0) == 0) ++n;
    return n;
}

bool contains(const std::vector<std::string>& lines, const std::string& text) {
    return std::find(lines.begin(), lines.end(), text) != lines.end();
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

void heartbeat(FakeHal& hal, Firmware& fw, int periods) {
    for (int i = 0; i < periods; ++i) {
        hal.signal_level = 1;
        run_loop(fw, hal, 200);
        hal.signal_level = 0;
        run_loop(fw, hal, 200);
    }
}

const int kOff = 1 - kFanActiveLevel;

}  // namespace

TEST(pico_fw_fan_off_before_anything_else) {
    FakeHal hal;
    Firmware fw(hal);
    CHECK(!hal.calls.empty());
    CHECK_EQ(hal.calls.front(), std::string("fan_init_off"));
    CHECK(!hal.fan_history.empty());
    CHECK_EQ(hal.fan_history.front(), kOff);
    auto lines = hal.uart_lines();
    CHECK(!lines.empty());
    CHECK(lines[0].rfind("LOG H2WAKE Pico firmware 3.0.0 (protocol 2", 0) == 0);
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
    CHECK(contains(hal.uart_lines(), "LOG servos attached at center; ready"));
}

TEST(pico_fw_no_tracking_during_boot) {
    FakeHal hal;
    Firmware fw(hal);
    hal.send("T 800 0");
    run_loop(fw, hal, 100);
    CHECK(attaches(hal).empty());
    CHECK_EQ(fw.controller().pan.angle, 90.0f);
}

TEST(pico_fw_tracking_over_uart_and_bad_packets) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    for (int i = 0; i < 10; ++i) {
        hal.send("T 800 0");
        run_loop(fw, hal, 70);
    }
    CHECK(fw.controller().pan.angle > 90);
    CHECK_EQ(fw.controller().tilt.angle, 90.0f);
    CHECK(last_pulse(hal, 14) > 1500u);
    CHECK_EQ(last_pulse(hal, 15), 1500u);
    CHECK(fw.controller().state == State::Tracking);
    CHECK(contains(hal.uart_lines(), "LOG link up"));

    uint32_t bad_before = fw.stats().rx_bad;
    char cs[3];
    std::snprintf(cs, sizeof(cs), "%02X", proto::checksum("T 5000 0", 8));
    hal.send_raw(std::string("\nT 999 0*00\n\nT 5000 0*") + cs + "\n");
    hal.send_raw(std::string("\x00\xff\xfeT 1 1\n", 9));
    run_loop(fw, hal, 20);
    CHECK(fw.stats().rx_bad >= bad_before + 2);
    CHECK(fw.uart_dropped() >= 1u);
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
    hal.send_raw("T 9");
    run_loop(fw, hal, 200);
    hal.send_raw("00 0*00\n");
    hal.send("P");
    hal.uart_tx.clear();
    run_loop(fw, hal, 10);
    CHECK_EQ(count_prefix(hal.uart_lines(), "PONG"), 1);
    CHECK_EQ(fw.controller().pan.angle, 90.0f);
}

TEST(pico_fw_ping_and_status_replies) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    hal.uart_tx.clear();
    hal.send("P");
    hal.send("S");
    run_loop(fw, hal, 10);
    auto lines = hal.uart_lines();
    CHECK(contains(lines, "PONG fw=3.0.0 proto=2 state=IDLE"));
    CHECK_EQ(count_prefix(lines, "STAT fw=3.0.0 state=IDLE link=1 pan=90.0 tilt=90.0 fan=0 sig=0 rx_ok=2 "), 1);
    CHECK_EQ(count_prefix(lines, "<bad>"), 0);
    // field() from protocol.hpp parses our replies
    for (auto& l : lines) {
        if (l.rfind("STAT", 0) == 0) {
            char v[16];
            CHECK(proto::field(l.c_str(), "uart_reinit", v, sizeof(v)));
            CHECK_EQ(std::string(v), std::string("0"));
            CHECK(proto::field(l.c_str(), "up", v, sizeof(v)));
        }
    }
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
    CHECK_EQ(count_prefix(lines, "PONG fw=3.0.0 proto=2"), 2);
    CHECK_EQ(count_prefix(lines, "STAT "), 1);
    CHECK(contains(lines,
                   "OK pan={'gpio': 14, 'direction': 1, 'min': 60.0, 'center': 90.0, 'max': 120.0, "
                   "'pulse_0_us': 1000.0, 'pulse_180_us': 2000.0, 'trim_us': 0.0} "
                   "tilt={'gpio': 15, 'direction': 1, 'min': 65.0, 'center': 90.0, 'max': 115.0, "
                   "'pulse_0_us': 1000.0, 'pulse_180_us': 2000.0, 'trim_us': 0.0}"));
    // USB commands do not count as Pi link traffic, and replies stay on USB.
    CHECK(!fw.controller().link_up);
    CHECK_EQ(count_prefix(hal.uart_lines(), "PONG"), 0);
}

TEST(pico_fw_fan_follows_heartbeat_on_gp16) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    heartbeat(hal, fw, 4);
    CHECK_EQ(hal.fan_pin, kFanActiveLevel);
    run_loop(fw, hal, 1300);
    CHECK_EQ(hal.fan_pin, kOff);
    auto lines = hal.uart_lines();
    CHECK(contains(lines, "LOG fan ON"));
    CHECK(contains(lines, "LOG fan OFF"));
}

TEST(pico_fw_fan_runs_during_boot_delay) {
    // core1 starts before the servos/UART are up: heartbeat works at once.
    FakeHal hal;
    Firmware fw(hal);
    for (int i = 0; i < 3; ++i) {
        hal.signal_level = 1;
        hal.sleep_ms(200);
        hal.signal_level = 0;
        hal.sleep_ms(200);
    }
    CHECK_EQ(hal.fan_pin, kFanActiveLevel);
}

TEST(pico_fw_fan_independent_of_uart_loss) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    hal.fail_reads = 1000000;  // UART broken the whole time
    heartbeat(hal, fw, 4);
    CHECK_EQ(hal.fan_pin, kFanActiveLevel);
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
    // two errors then a good read: no reinit
    hal.fail_reads = 2;
    run_loop(fw, hal, 30);
    CHECK_EQ(hal.uart_reinits, 1);
}

TEST(pico_fw_link_lost_and_recovered) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    for (int i = 0; i < 5; ++i) {
        hal.send("T 800 0");
        run_loop(fw, hal, 70);
    }
    float moved = fw.controller().pan.angle;
    run_loop(fw, hal, 2000);  // Pi silent
    CHECK(!fw.controller().link_up);
    CHECK(fw.controller().state == State::Hold);
    CHECK_EQ(fw.controller().pan.angle, moved);
    CHECK(contains(hal.uart_lines(), "LOG link lost"));
    CHECK(contains(hal.uart_lines(), "LOG state TRACKING -> HOLD no face"));
    run_loop(fw, hal, kReturnAfterMs + 3000);
    CHECK(fw.controller().state == State::Idle);
    CHECK_EQ(fw.controller().pan.angle, 90.0f);
    hal.send("N");
    run_loop(fw, hal, 10);
    CHECK(fw.controller().link_up);
    float before = fw.controller().pan.angle;
    hal.send("T 800 0");
    run_loop(fw, hal, 10);
    CHECK_EQ(fw.controller().pan.angle, before);  // resume without a jump
}

TEST(pico_fw_fan_test_command_is_bounded) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    hal.uart_tx.clear();
    hal.send("X fan 100");
    run_loop(fw, hal, 50);
    CHECK_EQ(hal.fan_pin, kFanActiveLevel);
    CHECK(contains(hal.uart_lines(), "OK fan forced on for 5.0s (max 5s)"));
    run_loop(fw, hal, kFanTestMaxMs);
    CHECK_EQ(hal.fan_pin, kOff);
}

TEST(pico_fw_bad_commands_do_not_crash) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    hal.uart_tx.clear();
    const char* bad[] = {"X pan nan", "X pan",        "X set pan gpio 3", "X set pan min 200",
                         "X sweep roll", "X us pan 1500", "X bogus",       "X fan inf",
                         "X set pan",  "X set roll min 1", "X set pan bogus 1", "X us",
                         "X ",         "X set pan center nan", "X a b c d e f g h i j", "T"};
    for (const char* p : bad) hal.send(p);
    run_loop(fw, hal, 50);
    auto replies = hal.uart_lines();
    int errors = count_prefix(replies, "ERR");
    CHECK_EQ(errors, static_cast<int>(sizeof(bad) / sizeof(bad[0])));
    CHECK_EQ(fw.controller().pan.gpio(), 14);
    CHECK_EQ(fw.controller().pan.minimum(), 60.0f);
    CHECK_EQ(fw.controller().pan.center(), 90.0f);
    // Garbage bytes of every value: never crashes, never replies OK.
    hal.uart_tx.clear();
    std::string noise;
    for (int i = 0; i < 4096; ++i) noise.push_back(static_cast<char>((i * 131 + 7) & 0xFF));
    hal.send_raw(noise);
    run_loop(fw, hal, 50);
    CHECK_EQ(count_prefix(hal.uart_lines(), "OK"), 0);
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
        for (const char* p : {"X cal", "X set pan center 95", "X set tilt direction -1", "X save"}) hal.send(p);
        run_loop(fw, hal, 20);
        auto lines = hal.uart_lines();
        CHECK(contains(lines, "OK test mode (tracking paused). 'end' to resume"));
        CHECK(contains(lines, "OK pan.center=95.0 (run 'save' to keep)"));
        CHECK(contains(lines, "OK saved to flash"));
        CHECK_EQ(hal.flash_writes, 1);
        CHECK(fw.controller().state == State::Test);
        // cal mode lasts 10 minutes, test mode 60 s
        run_loop(fw, hal, 70000);
        CHECK(fw.controller().state == State::Test);
    }
    {
        // "reboot": a new firmware object reads the record back.
        FakeHal hal2;
        hal2.flash = hal.flash;
        Firmware fw2(hal2);
        CHECK_EQ(fw2.controller().pan.center(), 95.0f);
        CHECK_EQ(fw2.controller().pan.angle, 95.0f);
        CHECK_EQ(fw2.controller().tilt.direction(), -1);
        fw2.start();
        CHECK_EQ(attaches(hal2)[0].pulse_us, 1528u);  // 1000 + 1000*95/180
        hal2.send("X reset-cal");
        run_loop(fw2, hal2, 10);
        CHECK_EQ(fw2.controller().pan.center(), 90.0f);
        FakeHal hal3;
        hal3.flash = hal2.flash;
        Firmware fw3(hal3);
        CHECK_EQ(fw3.controller().pan.center(), 90.0f);
    }
}

TEST(pico_fw_corrupt_flash_uses_defaults_and_logs) {
    FakeHal hal;
    CalRecord rec;
    AxisConfig pan = kPanDefaults;
    pan.center = 100;
    encode_calibration(pan, kTiltDefaults, &rec);
    rec.crc ^= 1;
    std::memcpy(hal.flash.data(), &rec, sizeof(rec));
    Firmware fw(hal);
    CHECK_EQ(fw.controller().pan.center(), 90.0f);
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
    // tracking is ignored in test mode
    hal.send("T -1000 0");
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
    run_loop(fw, hal, kTestTimeoutMs + 1000);  // test mode never sticks
    CHECK(fw.controller().state == State::Idle);
}

TEST(pico_fw_watchdog_fed_only_while_core1_alive) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    run_loop(fw, hal, 500);
    CHECK(hal.feeds > 0);
    CHECK(ticks_diff(hal.now_, hal.last_feed_ms) < 10);
    // Fan running when core1 dies.
    heartbeat(hal, fw, 3);
    CHECK_EQ(hal.fan_pin, kFanActiveLevel);
    hal.core1_stalled = true;
    uint32_t stalled_at = hal.now_;
    run_loop(fw, hal, 1000);
    CHECK(fw.core1_stalled());
    CHECK(ticks_diff(hal.last_feed_ms, stalled_at) <= kCore1StallMs);
    CHECK(ticks_diff(hal.now_, hal.last_feed_ms) > 500);  // watchdog will bite
    CHECK_EQ(hal.fan_pin, kOff);                          // core0 killed the fan
    CHECK(hal.kills >= 1);
    CHECK(contains(hal.uart_lines(), "LOG fan core stalled: fan off, watchdog reset follows"));
    // UART still answers for diagnosis until the reset.
    hal.uart_tx.clear();
    hal.send("P");
    run_loop(fw, hal, 10);
    CHECK_EQ(count_prefix(hal.uart_lines(), "PONG"), 1);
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
    heartbeat(hal, fw, 3);
    CHECK_EQ(hal.fan_pin, kFanActiveLevel);
    hal.uart_tx.clear();
    hal.send("X bootsel");
    run_loop(fw, hal, 10);
    CHECK_EQ(count_prefix(hal.uart_lines(), "OK rebooting into BOOTSEL"), 1);
    CHECK_EQ(hal.bootsel, 1);
    CHECK_EQ(hal.fan_pin, kOff);
    CHECK(!fw.attached(0));
    CHECK(!fw.attached(1));
    int detaches = 0;
    for (auto& e : hal.servo)
        if (e.kind == ServoEvent::Detach) ++detaches;
    CHECK_EQ(detaches, 2);
}

TEST(pico_fw_safe_shutdown) {
    FakeHal hal;
    Firmware fw(hal);
    fw.start();
    hal.send("X fan 3");
    run_loop(fw, hal, 20);
    CHECK_EQ(hal.fan_pin, kFanActiveLevel);
    fw.safe_shutdown();
    hal.sleep_ms(10);
    CHECK_EQ(hal.fan_pin, kOff);
    CHECK(!fw.attached(0));
    heartbeat(hal, fw, 3);  // kill is permanent until reset
    CHECK_EQ(hal.fan_pin, kOff);
}

TEST(pico_fw_runs_across_tick_wraparound) {
    FakeHal hal(0xFFFFFFFFu - 2500);  // wraps during the boot/attach phase
    Firmware fw(hal);
    fw.start();
    CHECK_EQ(attaches(hal).size(), 2u);
    CHECK(fw.controller().state == State::Idle);
    for (int i = 0; i < 10; ++i) {
        hal.send("T 800 0");
        run_loop(fw, hal, 70);
    }
    CHECK(fw.controller().pan.angle > 90);
    heartbeat(hal, fw, 3);
    CHECK_EQ(hal.fan_pin, kFanActiveLevel);
    run_loop(fw, hal, 1300);
    CHECK_EQ(hal.fan_pin, kOff);
    run_loop(fw, hal, kReturnAfterMs + 3000);
    CHECK(fw.controller().state == State::Idle);
    hal.uart_tx.clear();
    hal.send("S");
    run_loop(fw, hal, 10);
    auto lines = hal.uart_lines();
    bool ok = false;
    for (auto& l : lines) {
        char up[16];
        if (l.rfind("STAT", 0) == 0 && proto::field(l.c_str(), "up", up, sizeof(up))) ok = std::atoi(up) < 100;
    }
    CHECK(ok);
}
