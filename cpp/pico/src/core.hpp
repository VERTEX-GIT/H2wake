// H2WAKE Pico 2 firmware -- portable core (no hardware access).
//
//     +------------------------------------------------------------------+
//     |  THIS CODE RUNS ON THE PICO 2, NOT ON THE RASPBERRY PI 4B.       |
//     |  Build: cpp/pico (CMake + Pico SDK) -> h2wake_pico.uf2, copy it  |
//     |  to the BOOTSEL drive.  See docs/DEPLOYMENT_GUIDE.md.            |
//     +------------------------------------------------------------------+
//
// C++ firmware for the H2WAKE Pico 2 (protocol 4, behaviour of pico/main.py +
// pico/oled_status.py on main, plus the safety work of firmware 2.x: safe
// staggered servo attach, HOLD/RETURN states, calibration, watchdog).
// Everything in this file is compiled both for the RP2350 and on a PC for the
// unit tests (cpp/tests/test_pico_*.cpp); hardware sits behind `Hal` (core0)
// and `OledBus` (core1, oled.hpp).
//
// Dual-core split on the RP2350 (see main.cpp):
//   core0  UART0 + USB console, H packets, fan GP17, servo controller + PWM,
//          watchdog, flash calibration.  Everything safety-relevant.
//   core1  OLED status panel only (I2C0).  Reads a seqlock snapshot written
//          by core0; a dead/stuck display cannot affect the fan or servos.
//
// No exceptions, no RTTI, no heap.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>

#include "protocol.hpp"

#if defined(H2WAKE_PICO_DEVICE)
#define H2_BARRIER() __asm volatile("dmb" ::: "memory")
#else
#include <atomic>
#define H2_BARRIER() std::atomic_thread_fence(std::memory_order_seq_cst)
#endif

namespace h2wake::pico {

// =====================================================================
// Settings (identical to pico/main.py 2.0.0 unless noted).
// Servo values can also be changed without rebuilding: run calibration
// ("cal" over USB or tools/pico_cli.py) and "save" -- stored in flash.
// =====================================================================

constexpr const char* kFirmwareVersion = "4.0.0";
constexpr int kProtocolVersion = proto::kVersion;

constexpr uint32_t kUartBaud = 115200;
constexpr int kUartTxGpio = 0;  // Pico pin 1 -> Pi GPIO15 RXD (pin 10)
constexpr int kUartRxGpio = 1;  // Pico pin 2 <- Pi GPIO14 TXD (pin 8)

constexpr int kServoPwmHz = 50;
constexpr float kPulseAbsMinUs = 500;  // absolute clamp for any pulse we output
constexpr float kPulseAbsMaxUs = 2500;

// Tracking behaviour.
constexpr int kDeadZone = 90;          // |offset| <= 90/1000 does not move
constexpr float kMaxSpeedDps = 180;    // tracking speed at full offset (main: 28, too slow on the real build)
constexpr int32_t kControlMs = 20;
constexpr int32_t kDriveFreshMs = 220; // bridge 5 Hz updates, then stop integrating
constexpr float kAcceleration = 1500.0f; // deg/s^2
constexpr int32_t kMaxStepMs = 100;    // cap on the time one target integrates

// Startup.
constexpr uint32_t kBootDelayMs = 1500;  // let servo power settle
constexpr uint32_t kAttachGapMs = 400;   // pause between attaching pan and tilt

// Safe states.
constexpr int32_t kTargetStaleMs = 400;    // no T -> HOLD
constexpr int32_t kReturnAfterMs = 5000;   // HOLD this long -> RETURN to center
constexpr float kReturnSpeedDps = 15;      // return-to-center and test moves
constexpr int32_t kLinkTimeoutMs = 1200;   // no valid packet -> link LOST, fan off (main: 1200)
constexpr int32_t kRelaxAfterMs = 0;       // >0: detach PWM after idle (0 = never)
constexpr int32_t kTestTimeoutMs = 60000;  // test / move commands
constexpr int32_t kCalTimeoutMs = 600000;  // "cal"

// Fan (GP17): ON only while the latest H packet says D (drowsy) and is
// fresh; OFF on any other code, link loss, boot, fault and calibration.
constexpr int kFanGpio = 17;
constexpr int kFanActiveLevel = 1;  // 1: fan driver turns on with HIGH
constexpr uint32_t kFanPwmHz = 20000;  // PWM carrier: ON = 100 % duty, OFF = 0 %
constexpr int32_t kFanTestMaxMs = 5000;  // "fan <s>" test cap

// OLED on core1 (pico/oled_status.py on main).
// Controller is chosen at run time ("oled ssd1309|ssd1306", then "save"),
// so the prebuilt UF2 works with both modules.
enum class OledController : uint8_t { SSD1309 = 0, SSD1306 = 1 };  // SSD1306 adds the charge pump
constexpr OledController kOledDefaultController = OledController::SSD1309;
const char* oled_controller_name(OledController c);
constexpr uint8_t kOledAddress = 0;  // 0 = auto (0x3C, then 0x3D)
constexpr int kOledSdaGpio = 4;
constexpr int kOledSclGpio = 5;
// OLED RES (reset, active low) on GP3 = Pico pin 5, next to SDA/SCL.  The
// 2.42" SSD1309 module (JMD M242, 7-pin) needs a reset pulse after power-up;
// left floating it shows garbage.  -1 = no reset line.
constexpr int kOledResetGpio = 3;
constexpr uint32_t kOledResetMs = 10;
constexpr uint32_t kOledI2cHz = 100000;
constexpr uint32_t kOledPollMs = 125;
constexpr int32_t kOledRetryMs = 1000;
constexpr int32_t kDisplayStallMs = 3000;  // core1 alive counter frozen -> log once

// Robustness.
constexpr uint32_t kWatchdogMs = 4000;
constexpr size_t kMaxLineLength = 48;   // UART
constexpr uint32_t kPartialLineTimeoutMs = 50;
constexpr size_t kUsbMaxLineLength = 80;
constexpr uint32_t kUsbPartialLineTimeoutMs = 600000;
constexpr int kUartReinitAfterErrors = 3;
constexpr uint32_t kLoopSleepMs = 2;
constexpr uint32_t kRestartDelayMs = 2000;

// =====================================================================
// Tick helpers: uint32 milliseconds, wrap-safe like MicroPython ticks_diff.
// =====================================================================

inline int32_t ticks_diff(uint32_t newer, uint32_t older) {
    return static_cast<int32_t>(newer - older);
}
inline uint32_t ticks_add(uint32_t ticks, int32_t delta) {
    return ticks + static_cast<uint32_t>(delta);
}

template <class T>
inline T clamp(T v, T lo, T hi) {
    return v < lo ? lo : v > hi ? hi : v;
}

// Strict float parser for command arguments (like Python float() on one
// word, but no hex).  Returns false for garbage *and* for nan/inf.
bool parse_finite(const char* text, size_t len, float* out);

// =====================================================================
// Servo axis
// =====================================================================

enum class AxisKey : uint8_t { Gpio, Direction, Min, Center, Max, Pulse0, Pulse180, Trim };
constexpr int kAxisKeyCount = 8;
const char* axis_key_name(AxisKey key);
bool axis_key_from_name(const char* text, size_t len, AxisKey* out);

struct AxisConfig {
    int gpio;
    float direction;  // <0 -> -1, else 1 (int() truncation like Python)
    float min;
    float center;
    float max;
    float pulse_0_us;
    float pulse_180_us;
    float trim_us;

    float get(AxisKey key) const;
    void set(AxisKey key, float value);
};

constexpr AxisConfig kPanDefaults{14, 1, 60, 90, 120, 1000, 2000, 0};
constexpr AxisConfig kTiltDefaults{15, 1, 65, 90, 115, 1000, 2000, 0};

// Validates and normalises (direction -> +-1, center clamped into limits).
// On failure *why names the problem and `out` is untouched.
bool normalize_axis_config(const AxisConfig& in, AxisConfig* out, const char** why);

class Axis {
public:
    Axis(const char* name, const AxisConfig& config);

    // All-or-nothing: an invalid config leaves the axis unchanged.
    bool configure(const AxisConfig& config, const char** why = nullptr);
    AxisConfig config() const { return cfg_; }

    float pulse_us(float angle) const;
    float pulse_us() const { return pulse_us(angle); }

    bool track_step(int offset, int32_t elapsed_ms);
    bool move_to(float angle, float speed_dps = kReturnSpeedDps);  // false: non-finite
    bool slew_step(int32_t elapsed_ms);
    bool at_goal() const { return !has_goal; }
    void cancel_goal() { has_goal = false; }

    const char* name;
    int gpio() const { return cfg_.gpio; }
    int direction() const { return cfg_.direction < 0 ? -1 : 1; }
    float minimum() const { return cfg_.min; }
    float maximum() const { return cfg_.max; }
    float center() const { return cfg_.center; }

    float angle;
    bool has_goal = false;
    float goal = 0;
    float goal_speed = kReturnSpeedDps;

private:
    bool set_angle(float value);
    AxisConfig cfg_;
};

// =====================================================================
// core0 -> core1 display snapshot (seqlock; the writer never waits)
// =====================================================================

enum class LinkView : uint8_t { Wait, Online, Lost };

// What the OLED shows.  `code` is a protocol state code (N I O C A D S) or
// one of the panel-only codes below.
constexpr char kCodeStarting = 'W';  // "STARTING": no packet yet
constexpr char kCodeNoSignal = 'L';  // "NO SIGNAL": link lost
constexpr char kCodeCalMode = 'T';   // "CAL MODE": calibration / test
const char* display_label(char code);

struct DisplaySnapshot {
    LinkView link = LinkView::Wait;
    char code = kCodeStarting;
    bool tracking = false;
    bool fan = false;
    OledController controller = kOledDefaultController;
    uint32_t count = 0;
    uint16_t bad = 0;
    bool operator==(const DisplaySnapshot& o) const {
        return link == o.link && code == o.code && tracking == o.tracking && fan == o.fan &&
               controller == o.controller && count == o.count && bad == o.bad;
    }
    bool operator!=(const DisplaySnapshot& o) const { return !(*this == o); }
};

class SnapshotChannel {
public:
    void publish(const DisplaySnapshot& s);              // core0
    bool read(DisplaySnapshot* out, int tries = 8) const;  // core1; false: writer kept racing
    uint32_t sequence() const { return seq_; }

    // For tests: leave the channel in the middle of a write.
    void begin_write_for_test() { seq_ = seq_ + 1; }
    void end_write_for_test() { seq_ = seq_ + 1; }

private:
    volatile uint32_t seq_ = 0;
    volatile uint32_t bad_ = 0;
    volatile uint32_t w0_ = 0;  // link | code<<8 | tracking<<16 | controller<<17 | fan<<24
    volatile uint32_t w1_ = 0;  // count
};

// Watches a counter that another core increments.
class AliveMonitor {
public:
    explicit AliveMonitor(int32_t stall_ms) : stall_ms_(stall_ms) {}
    void reset(uint32_t now_ms, uint32_t alive) {
        last_alive_ = alive;
        last_change_ = now_ms;
    }
    bool alive(uint32_t now_ms, uint32_t alive_count) {
        if (alive_count != last_alive_) {
            last_alive_ = alive_count;
            last_change_ = now_ms;
        }
        return ticks_diff(now_ms, last_change_) < stall_ms_;
    }

private:
    int32_t stall_ms_;
    uint32_t last_alive_ = 0;
    uint32_t last_change_ = 0;
};

// =====================================================================
// Servo state machine
// =====================================================================

enum class State : uint8_t { Boot, Idle, Tracking, Hold, Return, Test, Relaxed };
const char* state_name(State state);

class Controller {
public:
    Controller(Axis& pan, Axis& tilt, uint32_t now_ms);

    void attached(uint32_t now_ms) { enter(State::Idle, now_ms, "attached"); }
    void on_packet(uint32_t now_ms);
    void on_target(int x, int y, uint32_t now_ms);
    void start_test(uint32_t now_ms, int32_t timeout_ms = kTestTimeoutMs);
    void end_test(uint32_t now_ms);
    bool tick(uint32_t now_ms);
    void enter(State state, uint32_t now_ms, const char* reason = "");

    Axis* axis(const char* name, size_t len);
    void set_sweep(Axis& axis);
    bool sweeping() const { return sweep_pos_ < sweep_len_; }

    // Events ("state A -> B why", "link up", "link lost"), FIFO.
    bool pop_event(char* out, size_t cap);
    bool has_event(const char* text) const;  // tests

    Axis& pan;
    Axis& tilt;
    State state = State::Boot;
    uint32_t state_since;
    bool has_target = false;
    uint32_t last_target_ms = 0;
    bool has_packet = false;
    uint32_t last_packet_ms = 0;
    uint32_t last_tick_ms;
    bool link_up = false;
    bool has_test_until = false;
    uint32_t test_until = 0;

private:
    struct Motion {
        float filtered = 0, speed = 0;
        bool active = false;
        bool step(Axis& axis, int target);
    };
    Motion x_motion_, y_motion_;
    int x_ = 0, y_ = 0;
    uint32_t control_ms_ = 0;
    void push_event(const char* text);

    struct SweepStep {
        Axis* axis;
        float angle;
    };
    SweepStep sweep_[3] = {};
    int sweep_len_ = 0;
    int sweep_pos_ = 0;

    static constexpr int kEventSlots = 8;
    static constexpr size_t kEventLen = 48;
    char events_[kEventSlots][kEventLen] = {};
    int ev_head_ = 0;
    int ev_count_ = 0;
};

// =====================================================================
// Calibration record (last flash sector on the RP2350)
// =====================================================================

constexpr uint32_t kCalMagic = 0x4B573248;  // "H2WK" little-endian
constexpr uint32_t kCalVersion = 2;         // 2: + OLED controller (version 1 still accepted)

struct CalAxisRecord {
    float direction, min, center, max, pulse_0_us, pulse_180_us, trim_us;
};
struct CalRecordV1 {  // firmware 3.0.0
    uint32_t magic;
    uint32_t version;
    CalAxisRecord pan;
    CalAxisRecord tilt;
    uint32_t crc;
};
struct CalRecord {
    uint32_t magic;
    uint32_t version;
    CalAxisRecord pan;
    CalAxisRecord tilt;
    uint32_t oled_controller;  // OledController
    uint32_t crc;              // CRC32 of everything above
};
static_assert(sizeof(CalRecordV1) == 68, "flash layout v1");
static_assert(sizeof(CalRecord) == 72, "flash layout v2");

uint32_t crc32(const void* data, size_t len);
void encode_calibration(const AxisConfig& pan, const AxisConfig& tilt, OledController oled, CalRecord* out);

enum class CalStatus : uint8_t { Empty, Ok, Corrupt };
struct CalLoad {
    CalStatus status;
    AxisConfig pan;
    AxisConfig tilt;
    OledController oled;
    uint32_t version;  // record version found (0 if none)
    char errors[64];  // "pan.min, tilt" -- entries ignored, like merge_calibration
};
// raw: the stored bytes (>= sizeof(CalRecord)); invalid record -> defaults.
CalLoad decode_calibration(const uint8_t* raw, size_t len);
// Overlay one stored axis on defaults: non-finite fields are ignored
// (error "<name>.<key>"), an invalid result falls back to defaults (error
// "<name>").  gpio is never overridden.
AxisConfig merge_axis(const char* name, const AxisConfig& defaults, const CalAxisRecord& saved,
                      char* errors, size_t cap);

// =====================================================================
// Hardware abstraction + firmware loop
// =====================================================================

class Hal {
public:
    virtual ~Hal() = default;

    virtual uint32_t now_ms() = 0;
    virtual void sleep_ms(uint32_t ms) = 0;

    // Fan output GP17.  fan_init_off() must leave it driven at the OFF level;
    // on the RP2350 main() already did this before anything else.
    virtual void fan_init_off() = 0;
    virtual void fan_write(bool on) = 0;

    // core1 display: snapshot hand-over and health (alive counter, panel found).
    virtual void display_publish(const DisplaySnapshot& snapshot) = 0;
    virtual uint32_t display_alive() = 0;
    virtual uint8_t display_address() = 0;  // I2C address of the detected OLED, 0 = none

    // UART0 to the Pi.  read: bytes (>=0), or -1 if the UART reported an
    // error since the last call.
    virtual int uart_read(uint8_t* buf, size_t cap) = 0;
    virtual void uart_write(const char* data, size_t len) = 0;
    virtual void uart_reinit() = 0;

    // USB CDC console (Thonny-like terminal / tools/pico_cli.py --port /dev/ttyACM0).
    virtual int usb_read(uint8_t* buf, size_t cap) = 0;
    virtual void usb_write(const char* data, size_t len) = 0;

    // Servo PWM, 50 Hz.  attach() starts the pulses at pulse_us.
    virtual void servo_attach(int gpio, uint32_t pulse_us) = 0;
    virtual void servo_write(int gpio, uint32_t pulse_us) = 0;
    virtual void servo_detach(int gpio) = 0;

    virtual void watchdog_enable(uint32_t timeout_ms) = 0;
    virtual void watchdog_feed() = 0;
    virtual bool watchdog_caused_reboot() = 0;

    // Calibration storage (one record).
    virtual bool storage_read(uint8_t* buf, size_t len) = 0;
    virtual bool storage_write(const uint8_t* data, size_t len) = 0;
    virtual bool storage_erase() = 0;

    virtual void reboot_bootsel() = 0;  // flush output, then USB BOOTSEL mode
    virtual void reset() = 0;
};

enum class Channel : uint8_t { Uart, Usb };

struct Stats {
    uint32_t packets = 0;    // valid H packets
    uint32_t unframed = 0;   // ... of which without checksum (Python Pi app)
    uint32_t rx_ok = 0;
    uint32_t rx_bad = 0;
    uint32_t targets = 0;
    uint32_t uart_reinit = 0;
};

extern const char kHelp[];

class Firmware {
public:
    explicit Firmware(Hal& hal);

    void start();      // boot delay, watchdog, staggered attach
    void loop_once();  // one main-loop iteration (core0)
    [[noreturn]] void run();

    void handle_payload(char* payload, uint32_t now, Channel channel);
    void handle_state(const proto::HostState& st, uint32_t now);
    void safe_shutdown();

    Controller& controller() { return ctrl_; }
    const Stats& stats() const { return stats_; }
    bool attached(int axis_index) const { return attached_[axis_index]; }
    bool watchdog_enabled() const { return wdt_enabled_; }
    bool display_stalled() const { return display_stalled_; }
    OledController oled_controller() const { return oled_; }
    bool fan_on() const { return fan_on_; }
    const proto::HostState& host() const { return host_; }
    DisplaySnapshot snapshot(uint32_t now) const;
    uint32_t uart_dropped() const { return reader_.dropped(); }

private:
    void log(const char* fmt, ...) __attribute__((format(printf, 2, 3)));
    void send(const char* payload, Channel channel);
    void read_uart(uint32_t now);
    void read_usb(uint32_t now);
    void status_line(uint32_t now, char* out, size_t cap);
    void oled_text(char* out, size_t cap);
    void handle_command(char* text, uint32_t now, char* reply, size_t cap);
    void ensure_attached();
    void write_servos();
    void attach(int index);
    void detach_all();
    void update_fan(uint32_t now);
    void publish_display(uint32_t now);
    void feed(uint32_t now);
    void wait(uint32_t ms);
    void save_calibration(char* reply, size_t cap);

    Hal& hal_;
    uint32_t boot_ms_;
    Axis pan_;
    Axis tilt_;
    Controller ctrl_;
    Axis* axes_[2];
    bool attached_[2] = {false, false};
    bool fan_on_ = false;
    bool fan_killed_ = false;
    bool forced_ = false;
    uint32_t force_until_ = 0;
    bool has_host_ = false;
    uint32_t last_host_ms_ = 0;
    proto::HostState host_;
    OledController oled_ = kOledDefaultController;
    bool has_published_ = false;
    DisplaySnapshot published_;
    int uart_errors_ = 0;
    uint16_t last_seq_ = 0;
    bool have_seq_ = false;
    proto::LineReader<kMaxLineLength> reader_{kPartialLineTimeoutMs};
    proto::LineReader<kUsbMaxLineLength> usb_reader_{kUsbPartialLineTimeoutMs};
    Stats stats_;
    bool wdt_enabled_ = false;
    AliveMonitor display_{kDisplayStallMs};
    bool display_stalled_ = false;
    bool pending_bootsel_ = false;
    bool halted_ = false;
};

}  // namespace h2wake::pico
