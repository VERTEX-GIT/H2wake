// H2WAKE Pico H firmware -- portable core (no hardware access).
//
//     +------------------------------------------------------------------+
//     |  THIS CODE RUNS ON THE PICO H, NOT ON THE RASPBERRY PI 4B.       |
//     |  Build: cpp/pico (CMake + Pico SDK) -> h2wake_pico.uf2, copy it  |
//     |  to the RPI-RP2 drive.  See docs/DEPLOYMENT_GUIDE.md.            |
//     +------------------------------------------------------------------+
//
// C++ port of pico/main.py (MicroPython firmware 2.0.0).  Same settings,
// same state machine, same line protocol (version 2, cpp/common/protocol.hpp),
// same command set and replies.  Everything in this file is compiled both for
// the RP2040 and on a PC for the unit tests (cpp/tests/test_pico_*.cpp);
// the hardware lives behind the `Hal` interface (main.cpp on the RP2040,
// a fake in the tests).
//
// Dual-core split on the RP2040 (see main.cpp):
//   core1  fan safety loop, ~1 kHz: GP16 -> FanTask -> GP17.  Never touches
//          the UART, so a dead link or a stuck command cannot affect the fan.
//   core0  UART + USB console, command processor, servo controller + PWM,
//          watchdog (fed only while core1 is alive), flash calibration.
// The two cores share only `FanShared` (single-writer 32-bit words).
//
// No exceptions, no RTTI, no heap.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>

#include "protocol.hpp"

#if defined(H2WAKE_PICO_DEVICE)
// Code the fan core runs goes to RAM (.time_critical is copied to SRAM by the
// SDK linker script): no XIP cache contention with core0, and nothing runs
// from flash while core0 programs the calibration sector.
#define H2_RAMFUNC __attribute__((section(".time_critical.h2wake"), noinline))
#define H2_BARRIER() __asm volatile("dmb" ::: "memory")
#else
#include <atomic>
#define H2_RAMFUNC
#define H2_BARRIER() std::atomic_thread_fence(std::memory_order_seq_cst)
#endif

namespace h2wake::pico {

// =====================================================================
// Settings (identical to pico/main.py 2.0.0 unless noted).
// Servo values can also be changed without rebuilding: run calibration
// ("cal" over USB or tools/pico_cli.py) and "save" -- stored in flash.
// =====================================================================

constexpr const char* kFirmwareVersion = "3.0.0";
constexpr int kProtocolVersion = proto::kVersion;  // 2

constexpr uint32_t kUartBaud = 115200;
constexpr int kUartTxGpio = 0;  // Pico pin 1 -> Pi GPIO15 RXD (pin 10)
constexpr int kUartRxGpio = 1;  // Pico pin 2 <- Pi GPIO14 TXD (pin 8)

constexpr int kServoPwmHz = 50;
constexpr float kPulseAbsMinUs = 500;  // absolute clamp for any pulse we output
constexpr float kPulseAbsMaxUs = 2500;

// Tracking behaviour.
constexpr int kDeadZone = 90;          // |offset| <= 90/1000 does not move
constexpr float kMaxSpeedDps = 28;     // tracking speed at full offset
constexpr int32_t kMinUpdateMs = 30;   // ignore targets faster than this
constexpr int32_t kMaxStepMs = 100;    // cap on the time one target integrates

// Startup.
constexpr uint32_t kBootDelayMs = 1500;  // let servo power settle
constexpr uint32_t kAttachGapMs = 400;   // pause between attaching pan and tilt

// Safe states.
constexpr int32_t kTargetStaleMs = 400;    // no T -> HOLD
constexpr int32_t kReturnAfterMs = 5000;   // HOLD this long -> RETURN to center
constexpr float kReturnSpeedDps = 15;      // return-to-center and test moves
constexpr int32_t kLinkTimeoutMs = 1500;   // no valid packet -> link lost
constexpr int32_t kRelaxAfterMs = 0;       // >0: detach PWM after idle (0 = never)
constexpr int32_t kTestTimeoutMs = 60000;  // test / move commands
constexpr int32_t kCalTimeoutMs = 600000;  // "cal"

// Fan.
constexpr int kFanSignalGpio = 16;
constexpr int kFanGpio = 17;
constexpr int kFanActiveLevel = 1;  // 1: fan driver turns on with HIGH
constexpr int32_t kFanTimeoutMs = 1200;
constexpr int32_t kFanDebounceMs = 15;
constexpr int kFanMinEdges = 2;
constexpr int32_t kFanMinPeriodMs = 150;
constexpr int32_t kFanMaxPeriodMs = 1000;
constexpr int32_t kFanTestMaxMs = 5000;

// Robustness.
constexpr uint32_t kWatchdogMs = 4000;
constexpr int32_t kCore1StallMs = 250;  // core1 alive counter frozen this long -> stop feeding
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
// Fan heartbeat (runs on core1 on the RP2040)
// =====================================================================

class FanHeartbeat {
public:
    FanHeartbeat(int initial_level, uint32_t now_ms);
    void force(uint32_t now_ms, int32_t duration_ms);  // clamped 0..kFanTestMaxMs
    bool update(int level, uint32_t now_ms);
    bool on() const { return on_; }
    int edges() const { return edges_; }

private:
    void rising(uint32_t now_ms);

    int stable_;
    int candidate_;
    uint32_t candidate_since_;
    bool has_rise_ = false;
    uint32_t last_rise_ = 0;
    int edges_ = 0;
    bool on_ = false;
    bool forced_ = false;
    uint32_t forced_until_ = 0;
};

// Words shared between the cores.  Each word has exactly one writer, so no
// read-modify-write atomics are needed (Cortex-M0+ has none).
struct FanShared {
    // written by core0
    volatile uint32_t force_ms = 0;
    volatile uint32_t force_seq = 0;
    volatile uint32_t kill = 0;  // nonzero: fan off for good (until reset)
    // written by core1
    volatile uint32_t on = 0;
    volatile uint32_t signal = 0;
    volatile uint32_t alive = 0;
};

// core0 side
void fan_request_force(FanShared& shared, int32_t duration_ms);

// core1 side: one iteration of the fan safety loop.
class FanTask {
public:
    FanTask(int initial_level, uint32_t now_ms) : hb_(initial_level, now_ms) {}
    bool step(int level, uint32_t now_ms, FanShared& shared);

private:
    FanHeartbeat hb_;
    uint32_t seen_seq_ = 0;
};

// core0: feed the watchdog only while core1's alive counter keeps moving.
class Core1Monitor {
public:
    void reset(uint32_t now_ms, uint32_t alive) {
        last_alive_ = alive;
        last_change_ = now_ms;
    }
    bool alive(uint32_t now_ms, uint32_t alive_count) {
        if (alive_count != last_alive_) {
            last_alive_ = alive_count;
            last_change_ = now_ms;
        }
        return ticks_diff(now_ms, last_change_) < kCore1StallMs;
    }

private:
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
    bool on_target(int x, int y, uint32_t now_ms);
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
// Calibration record (last flash sector on the RP2040)
// =====================================================================

constexpr uint32_t kCalMagic = 0x4B573248;  // "H2WK" little-endian
constexpr uint32_t kCalVersion = 1;

struct CalAxisRecord {
    float direction, min, center, max, pulse_0_us, pulse_180_us, trim_us;
};
struct CalRecord {
    uint32_t magic;
    uint32_t version;
    CalAxisRecord pan;
    CalAxisRecord tilt;
    uint32_t crc;  // CRC32 of everything above
};
static_assert(sizeof(CalRecord) == 68, "flash layout");

uint32_t crc32(const void* data, size_t len);
void encode_calibration(const AxisConfig& pan, const AxisConfig& tilt, CalRecord* out);

enum class CalStatus : uint8_t { Empty, Ok, Corrupt };
struct CalLoad {
    CalStatus status;
    AxisConfig pan;
    AxisConfig tilt;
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

    // Fan output.  fan_init_off() must leave GP17 driven at the OFF level;
    // on the RP2040 main() already did this before anything else.
    virtual void fan_init_off() = 0;
    virtual void fan_force(int32_t duration_ms) = 0;  // ask core1
    virtual void fan_kill() = 0;                      // off until reset
    virtual bool fan_on() = 0;                        // published by core1
    virtual int fan_signal() = 0;                     // GP16 level
    virtual uint32_t core1_alive() = 0;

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
    void safe_shutdown();

    Controller& controller() { return ctrl_; }
    const Stats& stats() const { return stats_; }
    bool attached(int axis_index) const { return attached_[axis_index]; }
    bool watchdog_enabled() const { return wdt_enabled_; }
    bool core1_stalled() const { return core1_stalled_; }
    uint32_t uart_dropped() const { return reader_.dropped(); }

private:
    void log(const char* fmt, ...) __attribute__((format(printf, 2, 3)));
    void send(const char* payload, Channel channel);
    void read_uart(uint32_t now);
    void read_usb(uint32_t now);
    void status_line(uint32_t now, char* out, size_t cap);
    void handle_command(char* text, uint32_t now, char* reply, size_t cap);
    void ensure_attached();
    void write_servos();
    void attach(int index);
    void detach_all();
    void observe_fan();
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
    int uart_errors_ = 0;
    proto::LineReader<kMaxLineLength> reader_{kPartialLineTimeoutMs};
    proto::LineReader<kUsbMaxLineLength> usb_reader_{kUsbPartialLineTimeoutMs};
    Stats stats_;
    bool wdt_enabled_ = false;
    Core1Monitor core1_;
    bool core1_stalled_ = false;
    bool pending_bootsel_ = false;
    bool halted_ = false;
};

}  // namespace h2wake::pico
