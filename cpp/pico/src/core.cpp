// H2WAKE Pico H firmware -- portable core.  See core.hpp.
#include "core.hpp"

#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace h2wake::pico {

// ---------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------

bool parse_finite(const char* text, size_t len, float* out) {
    char buf[32];
    if (len == 0 || len >= sizeof(buf)) return false;
    for (size_t i = 0; i < len; ++i) {
        char ch = text[i];
        if (ch == 'x' || ch == 'X' || ch == ' ') return false;  // no hex
        buf[i] = ch;
    }
    buf[len] = '\0';
    char* end = nullptr;
    float value = std::strtof(buf, &end);
    if (end != buf + len || !std::isfinite(value)) return false;
    *out = value;
    return true;
}

namespace {

bool word_is(const char* w, size_t len, const char* text) {
    return std::strlen(text) == len && std::memcmp(w, text, len) == 0;
}

// Python repr()-like float: "60.0", "92.5", "1000.0".
const char* num(float value, char* buf, size_t cap) {
    std::snprintf(buf, cap, "%.3f", static_cast<double>(value));
    char* dot = std::strchr(buf, '.');
    if (dot) {
        char* end = buf + std::strlen(buf) - 1;
        while (end > dot + 1 && *end == '0') *end-- = '\0';
    }
    return buf;
}

uint32_t pulse_round(float us) {
    us = clamp(us, kPulseAbsMinUs, kPulseAbsMaxUs);
    return static_cast<uint32_t>(us + 0.5f);
}

void append_error(char* errors, size_t cap, const char* a, const char* b = nullptr) {
    size_t used = std::strlen(errors);
    if (used >= cap - 1) return;
    std::snprintf(errors + used, cap - used, "%s%s%s%s", used ? ", " : "", a, b ? "." : "", b ? b : "");
}

}  // namespace

// ---------------------------------------------------------------------
// Axis
// ---------------------------------------------------------------------

static const char* const kAxisKeyNames[kAxisKeyCount] = {
    "gpio", "direction", "min", "center", "max", "pulse_0_us", "pulse_180_us", "trim_us"};

const char* axis_key_name(AxisKey key) { return kAxisKeyNames[static_cast<int>(key)]; }

bool axis_key_from_name(const char* text, size_t len, AxisKey* out) {
    for (int i = 0; i < kAxisKeyCount; ++i) {
        if (word_is(text, len, kAxisKeyNames[i])) {
            *out = static_cast<AxisKey>(i);
            return true;
        }
    }
    return false;
}

float AxisConfig::get(AxisKey key) const {
    switch (key) {
        case AxisKey::Gpio: return static_cast<float>(gpio);
        case AxisKey::Direction: return direction;
        case AxisKey::Min: return min;
        case AxisKey::Center: return center;
        case AxisKey::Max: return max;
        case AxisKey::Pulse0: return pulse_0_us;
        case AxisKey::Pulse180: return pulse_180_us;
        case AxisKey::Trim: return trim_us;
    }
    return 0;
}

void AxisConfig::set(AxisKey key, float value) {
    switch (key) {
        case AxisKey::Gpio: break;  // pins are never changed at run time
        case AxisKey::Direction: direction = value; break;
        case AxisKey::Min: min = value; break;
        case AxisKey::Center: center = value; break;
        case AxisKey::Max: max = value; break;
        case AxisKey::Pulse0: pulse_0_us = value; break;
        case AxisKey::Pulse180: pulse_180_us = value; break;
        case AxisKey::Trim: trim_us = value; break;
    }
}

bool normalize_axis_config(const AxisConfig& in, AxisConfig* out, const char** why) {
    const char* problem = nullptr;
    if (!std::isfinite(in.direction)) problem = "direction must be a finite number";
    else if (!std::isfinite(in.min)) problem = "min must be a finite number";
    else if (!std::isfinite(in.max)) problem = "max must be a finite number";
    else if (!(0 <= in.min && in.min < in.max && in.max <= 180)) problem = "need 0 <= min < max <= 180";
    else if (!std::isfinite(in.center)) problem = "center must be a finite number";
    else if (!std::isfinite(in.pulse_0_us)) problem = "pulse_0_us must be a finite number";
    else if (!std::isfinite(in.pulse_180_us)) problem = "pulse_180_us must be a finite number";
    else if (!std::isfinite(in.trim_us)) problem = "trim_us must be a finite number";
    if (problem) {
        if (why) *why = problem;
        return false;
    }
    AxisConfig n = in;
    // int(direction) < 0 -> -1 (truncation toward zero, like Python int()).
    n.direction = static_cast<int>(in.direction) < 0 ? -1.0f : 1.0f;
    n.center = clamp(in.center, in.min, in.max);
    *out = n;
    return true;
}

Axis::Axis(const char* axis_name, const AxisConfig& config) : name(axis_name), angle(config.center), cfg_(config) {
    configure(config);
    angle = cfg_.center;
}

bool Axis::configure(const AxisConfig& config, const char** why) {
    AxisConfig n;
    if (!normalize_axis_config(config, &n, why)) return false;
    cfg_ = n;
    angle = clamp(angle, cfg_.min, cfg_.max);
    return true;
}

float Axis::pulse_us(float at) const {
    float span = cfg_.pulse_180_us - cfg_.pulse_0_us;
    float pulse = cfg_.pulse_0_us + span * at / 180.0f + cfg_.trim_us;
    return clamp(pulse, kPulseAbsMinUs, kPulseAbsMaxUs);
}

bool Axis::track_step(int offset, int32_t elapsed_ms) {
    int mag_raw = offset < 0 ? -offset : offset;
    if (mag_raw <= kDeadZone || elapsed_ms <= 0) return false;
    float magnitude = static_cast<float>(mag_raw - kDeadZone) / static_cast<float>(1000 - kDeadZone);
    int sign = offset > 0 ? direction() : -direction();
    float step = static_cast<float>(sign) * magnitude * kMaxSpeedDps * static_cast<float>(elapsed_ms) / 1000.0f;
    return set_angle(angle + step);
}

bool Axis::move_to(float target, float speed_dps) {
    if (!std::isfinite(target)) return false;
    goal = clamp(target, cfg_.min, cfg_.max);
    goal_speed = speed_dps;
    has_goal = true;
    return true;
}

bool Axis::slew_step(int32_t elapsed_ms) {
    if (!has_goal || elapsed_ms <= 0) return false;
    float max_step = goal_speed * static_cast<float>(elapsed_ms) / 1000.0f;
    float delta = goal - angle;
    if (std::fabs(delta) <= max_step) {
        bool changed = set_angle(goal);
        has_goal = false;
        return changed;
    }
    return set_angle(angle + (delta > 0 ? max_step : -max_step));
}

bool Axis::set_angle(float value) {
    value = clamp(value, cfg_.min, cfg_.max);
    if (value == angle) return false;
    angle = value;
    return true;
}

// ---------------------------------------------------------------------
// Fan heartbeat (core1).  Integer-only; placed in RAM on the RP2040.
// ---------------------------------------------------------------------

H2_RAMFUNC FanHeartbeat::FanHeartbeat(int initial_level, uint32_t now_ms)
    : stable_(initial_level ? 1 : 0), candidate_(stable_), candidate_since_(now_ms) {}

H2_RAMFUNC void FanHeartbeat::force(uint32_t now_ms, int32_t duration_ms) {
    duration_ms = clamp<int32_t>(duration_ms, 0, kFanTestMaxMs);
    forced_ = duration_ms != 0;
    forced_until_ = ticks_add(now_ms, duration_ms);
}

H2_RAMFUNC bool FanHeartbeat::update(int level, uint32_t now_ms) {
    level = level ? 1 : 0;
    if (level != candidate_) {
        candidate_ = level;
        candidate_since_ = now_ms;
    } else if (level != stable_ && ticks_diff(now_ms, candidate_since_) >= kFanDebounceMs) {
        stable_ = level;
        if (level) rising(now_ms);
    }

    if (has_rise_ && ticks_diff(now_ms, last_rise_) >= kFanTimeoutMs) {
        has_rise_ = false;
        edges_ = 0;
        on_ = false;
    }

    if (forced_) {
        if (ticks_diff(forced_until_, now_ms) > 0) return true;
        forced_ = false;
    }
    return on_;
}

H2_RAMFUNC void FanHeartbeat::rising(uint32_t now_ms) {
    if (!has_rise_) {
        edges_ = 1;
    } else {
        int32_t period = ticks_diff(now_ms, last_rise_);
        if (period < kFanMinPeriodMs) {
            // Too fast to be the Pi heartbeat: noisy line -> off, recount.
            edges_ = 0;
            on_ = false;
            return;
        }
        if (edges_ == 0 || period > kFanMaxPeriodMs) {
            edges_ = 1;
        } else {
            ++edges_;
        }
    }
    has_rise_ = true;
    last_rise_ = now_ms;
    if (edges_ >= kFanMinEdges) on_ = true;
}

void fan_request_force(FanShared& shared, int32_t duration_ms) {
    shared.force_ms = static_cast<uint32_t>(clamp<int32_t>(duration_ms, 0, kFanTestMaxMs));
    H2_BARRIER();
    shared.force_seq = shared.force_seq + 1;  // single writer (core0)
}

H2_RAMFUNC bool FanTask::step(int level, uint32_t now_ms, FanShared& shared) {
    bool on = false;
    if (!shared.kill) {
        uint32_t seq = shared.force_seq;
        H2_BARRIER();
        if (seq != seen_seq_) {
            seen_seq_ = seq;
            hb_.force(now_ms, static_cast<int32_t>(shared.force_ms));
        }
        on = hb_.update(level, now_ms);
    }
    shared.signal = level ? 1u : 0u;
    shared.on = on ? 1u : 0u;
    H2_BARRIER();
    shared.alive = shared.alive + 1;  // single writer (core1)
    return on;
}

// ---------------------------------------------------------------------
// Controller
// ---------------------------------------------------------------------

const char* state_name(State state) {
    switch (state) {
        case State::Boot: return "BOOT";
        case State::Idle: return "IDLE";
        case State::Tracking: return "TRACKING";
        case State::Hold: return "HOLD";
        case State::Return: return "RETURN";
        case State::Test: return "TEST";
        case State::Relaxed: return "RELAXED";
    }
    return "?";
}

Controller::Controller(Axis& pan_axis, Axis& tilt_axis, uint32_t now_ms)
    : pan(pan_axis), tilt(tilt_axis), state_since(now_ms), last_tick_ms(now_ms) {}

void Controller::push_event(const char* text) {
    if (ev_count_ == kEventSlots) {  // full: drop the oldest
        ev_head_ = (ev_head_ + 1) % kEventSlots;
        --ev_count_;
    }
    int slot = (ev_head_ + ev_count_) % kEventSlots;
    std::snprintf(events_[slot], kEventLen, "%s", text);
    ++ev_count_;
}

bool Controller::pop_event(char* out, size_t cap) {
    if (!ev_count_) return false;
    std::snprintf(out, cap, "%s", events_[ev_head_]);
    ev_head_ = (ev_head_ + 1) % kEventSlots;
    --ev_count_;
    return true;
}

bool Controller::has_event(const char* text) const {
    for (int i = 0; i < ev_count_; ++i) {
        if (std::strcmp(events_[(ev_head_ + i) % kEventSlots], text) == 0) return true;
    }
    return false;
}

void Controller::enter(State next, uint32_t now_ms, const char* reason) {
    if (next == state) return;
    char text[kEventLen];
    std::snprintf(text, sizeof(text), "state %s -> %s %s", state_name(state), state_name(next), reason);
    push_event(text);
    state = next;
    state_since = now_ms;
}

void Controller::on_packet(uint32_t now_ms) {
    last_packet_ms = now_ms;
    has_packet = true;
    if (!link_up) {
        link_up = true;
        push_event("link up");
    }
}

bool Controller::on_target(int x, int y, uint32_t now_ms) {
    if (state == State::Test || state == State::Boot) return false;
    int32_t elapsed = 0;
    if (has_target) {
        elapsed = ticks_diff(now_ms, last_target_ms);
        if (state == State::Tracking && elapsed < kMinUpdateMs) return false;
        if (state != State::Tracking) elapsed = 0;  // resume: do not integrate the gap
    }
    has_target = true;
    last_target_ms = now_ms;
    pan.cancel_goal();
    tilt.cancel_goal();
    enter(State::Tracking, now_ms, "face");
    if (elapsed > kMaxStepMs) elapsed = kMaxStepMs;
    bool a = pan.track_step(x, elapsed);
    bool b = tilt.track_step(y, elapsed);
    return a || b;
}

void Controller::start_test(uint32_t now_ms, int32_t timeout_ms) {
    has_test_until = true;
    test_until = ticks_add(now_ms, timeout_ms);
    enter(State::Test, now_ms, "test");
}

void Controller::end_test(uint32_t now_ms) {
    has_test_until = false;
    sweep_len_ = sweep_pos_ = 0;
    pan.cancel_goal();
    tilt.cancel_goal();
    has_target = false;
    enter(State::Hold, now_ms, "test end");
}

Axis* Controller::axis(const char* name, size_t len) {
    if (word_is(name, len, "pan")) return &pan;
    if (word_is(name, len, "tilt")) return &tilt;
    return nullptr;
}

void Controller::set_sweep(Axis& a) {
    sweep_[0] = {&a, a.minimum()};
    sweep_[1] = {&a, a.maximum()};
    sweep_[2] = {&a, a.center()};
    sweep_len_ = 3;
    sweep_pos_ = 0;
}

bool Controller::tick(uint32_t now_ms) {
    int32_t elapsed = ticks_diff(now_ms, last_tick_ms);
    if (elapsed > kMaxStepMs) elapsed = kMaxStepMs;
    last_tick_ms = now_ms;

    if (link_up && has_packet && ticks_diff(now_ms, last_packet_ms) >= kLinkTimeoutMs) {
        link_up = false;
        push_event("link lost");
    }

    switch (state) {
        case State::Test:
            if (has_test_until && ticks_diff(now_ms, test_until) >= 0) {
                end_test(now_ms);
            } else if (sweeping() && pan.at_goal() && tilt.at_goal()) {
                SweepStep step = sweep_[sweep_pos_++];
                step.axis->move_to(step.angle);
            }
            break;
        case State::Tracking:
            if (ticks_diff(now_ms, last_target_ms) >= kTargetStaleMs) {
                enter(State::Hold, now_ms, link_up ? "no face" : "link lost");
            }
            break;
        case State::Hold:
            if (ticks_diff(now_ms, state_since) >= kReturnAfterMs) {
                pan.move_to(pan.center());
                tilt.move_to(tilt.center());
                enter(State::Return, now_ms);
            }
            break;
        case State::Return:
            if (pan.at_goal() && tilt.at_goal()) enter(State::Idle, now_ms, "centered");
            break;
        case State::Idle:
            if (kRelaxAfterMs > 0 && ticks_diff(now_ms, state_since) >= kRelaxAfterMs) {
                enter(State::Relaxed, now_ms);
            }
            break;
        case State::Boot:
        case State::Relaxed:
            break;
    }

    bool a = pan.slew_step(elapsed);
    bool b = tilt.slew_step(elapsed);
    return a || b;
}

// ---------------------------------------------------------------------
// Calibration record
// ---------------------------------------------------------------------

uint32_t crc32(const void* data, size_t len) {
    const uint8_t* p = static_cast<const uint8_t*>(data);
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= p[i];
        for (int b = 0; b < 8; ++b) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}

static void to_record(const AxisConfig& c, CalAxisRecord* r) {
    *r = {c.direction, c.min, c.center, c.max, c.pulse_0_us, c.pulse_180_us, c.trim_us};
}

void encode_calibration(const AxisConfig& pan, const AxisConfig& tilt, CalRecord* out) {
    std::memset(out, 0, sizeof(*out));
    out->magic = kCalMagic;
    out->version = kCalVersion;
    to_record(pan, &out->pan);
    to_record(tilt, &out->tilt);
    out->crc = crc32(out, offsetof(CalRecord, crc));
}

AxisConfig merge_axis(const char* name, const AxisConfig& defaults, const CalAxisRecord& saved,
                      char* errors, size_t cap) {
    AxisConfig config = defaults;
    const struct {
        AxisKey key;
        float value;
    } fields[] = {
        {AxisKey::Direction, saved.direction}, {AxisKey::Min, saved.min},
        {AxisKey::Center, saved.center},       {AxisKey::Max, saved.max},
        {AxisKey::Pulse0, saved.pulse_0_us},   {AxisKey::Pulse180, saved.pulse_180_us},
        {AxisKey::Trim, saved.trim_us},
    };
    for (const auto& f : fields) {
        if (std::isfinite(f.value)) {
            config.set(f.key, f.value);
        } else {
            append_error(errors, cap, name, axis_key_name(f.key));
        }
    }
    AxisConfig normalized;
    if (!normalize_axis_config(config, &normalized, nullptr)) {
        append_error(errors, cap, name);
        return defaults;
    }
    return normalized;
}

CalLoad decode_calibration(const uint8_t* raw, size_t len) {
    CalLoad result{CalStatus::Empty, kPanDefaults, kTiltDefaults, {0}};
    if (!raw || len < sizeof(CalRecord)) return result;
    CalRecord rec;
    std::memcpy(&rec, raw, sizeof(rec));
    if (rec.magic == 0xFFFFFFFFu) return result;  // erased flash: never saved
    if (rec.magic != kCalMagic || rec.version != kCalVersion ||
        rec.crc != crc32(&rec, offsetof(CalRecord, crc))) {
        result.status = CalStatus::Corrupt;
        return result;
    }
    result.status = CalStatus::Ok;
    result.pan = merge_axis("pan", kPanDefaults, rec.pan, result.errors, sizeof(result.errors));
    result.tilt = merge_axis("tilt", kTiltDefaults, rec.tilt, result.errors, sizeof(result.errors));
    return result;
}

// ---------------------------------------------------------------------
// Firmware
// ---------------------------------------------------------------------

const char kHelp[] =
    "commands: status | ping | cal | end | center | pan <deg> | tilt <deg> | "
    "sweep pan|tilt | fan <seconds> | set <pan|tilt> <key> <value> | "
    "save | reset-cal | show | bootsel | help    (keys: min center max direction "
    "pulse_0_us pulse_180_us trim_us)";

namespace {
// Fan output OFF is the very first thing the firmware object does.
uint32_t fan_off_then_now(Hal& hal) {
    hal.fan_init_off();
    return hal.now_ms();
}
}  // namespace

Firmware::Firmware(Hal& hal)
    : hal_(hal),
      boot_ms_(fan_off_then_now(hal)),
      pan_("pan", kPanDefaults),
      tilt_("tilt", kTiltDefaults),
      ctrl_(pan_, tilt_, boot_ms_),
      axes_{&pan_, &tilt_} {
    core1_.reset(boot_ms_, hal_.core1_alive());

    uint8_t raw[sizeof(CalRecord)];
    CalLoad cal{CalStatus::Empty, kPanDefaults, kTiltDefaults, {0}};
    if (hal_.storage_read(raw, sizeof(raw))) cal = decode_calibration(raw, sizeof(raw));
    pan_.configure(cal.pan);
    tilt_.configure(cal.tilt);
    pan_.angle = pan_.center();
    tilt_.angle = tilt_.center();

    log("H2WAKE Pico firmware %s (protocol %d, C++ dual-core)", kFirmwareVersion, kProtocolVersion);
    if (hal_.watchdog_caused_reboot()) log("previous reset was caused by the watchdog");
    if (cal.status == CalStatus::Corrupt) log("calibration record unreadable (CRC/version); using defaults");
    if (cal.errors[0]) log("calibration ignored for: %s", cal.errors);
}

void Firmware::log(const char* fmt, ...) {
    char text[200];
    std::memcpy(text, "LOG ", 4);
    va_list args;
    va_start(args, fmt);
    std::vsnprintf(text + 4, sizeof(text) - 4, fmt, args);
    va_end(args);
    send(text, Channel::Uart);
    send(text, Channel::Usb);
}

void Firmware::send(const char* payload, Channel channel) {
    char out[440];
    size_t n = proto::frame(payload, out, sizeof(out), false);
    if (!n) return;
    if (channel == Channel::Uart) {
        hal_.uart_write(out, n);
    } else {
        hal_.usb_write(out, n);
    }
}

void Firmware::read_uart(uint32_t now) {
    uint8_t buf[256];
    int n = hal_.uart_read(buf, sizeof(buf));
    if (n < 0) {
        if (++uart_errors_ >= kUartReinitAfterErrors) {
            ++stats_.uart_reinit;
            hal_.uart_reinit();
            uart_errors_ = 0;
            log("UART re-initialised");
        }
        return;
    }
    uart_errors_ = 0;
    for (int i = 0; i < n; ++i) {
        const char* line = reader_.push(buf[i], now);
        if (!line) continue;
        char tmp[kMaxLineLength + 1];
        std::snprintf(tmp, sizeof(tmp), "%s", line);
        char* payload = proto::unframe(tmp, true);
        if (!payload) {
            ++stats_.rx_bad;
            continue;
        }
        ++stats_.rx_ok;
        handle_payload(payload, now, Channel::Uart);
    }
}

void Firmware::read_usb(uint32_t now) {
    uint8_t buf[64];
    int n = hal_.usb_read(buf, sizeof(buf));
    for (int i = 0; i < n; ++i) {
        const char* line = usb_reader_.push(buf[i], now);
        if (!line) continue;
        char tmp[kUsbMaxLineLength + 1];
        std::snprintf(tmp, sizeof(tmp), "%s", line);
        char* payload = proto::unframe(tmp, false);  // typed by hand: checksum optional
        if (payload && *payload) handle_payload(payload, now, Channel::Usb);
    }
}

void Firmware::handle_payload(char* payload, uint32_t now, Channel channel) {
    if (channel == Channel::Uart) ctrl_.on_packet(now);
    if (std::strcmp(payload, "N") == 0) return;
    if (payload[0] == 'T' && payload[1] == ' ') {
        int x, y;
        if (!proto::parse_target(payload, &x, &y)) {
            ++stats_.rx_bad;
            return;
        }
        ++stats_.targets;
        if (ctrl_.on_target(x, y, now)) write_servos();
        return;
    }
    char reply[400];
    if (std::strcmp(payload, "P") == 0 || std::strcmp(payload, "ping") == 0) {
        std::snprintf(reply, sizeof(reply), "PONG fw=%s proto=%d state=%s", kFirmwareVersion,
                      kProtocolVersion, state_name(ctrl_.state));
        send(reply, channel);
        return;
    }
    if (std::strcmp(payload, "S") == 0 || std::strcmp(payload, "status") == 0) {
        status_line(now, reply, sizeof(reply));
        send(reply, channel);
        return;
    }
    char* text = payload;
    if (payload[0] == 'X' && payload[1] == ' ') text = payload + 2;
    handle_command(text, now, reply, sizeof(reply));
    send(reply, channel);
    if (pending_bootsel_) {
        pending_bootsel_ = false;
        safe_shutdown();
        hal_.reboot_bootsel();  // does not return on the RP2040
        halted_ = true;
    }
}

void Firmware::status_line(uint32_t now, char* out, size_t cap) {
    std::snprintf(out, cap,
                  "STAT fw=%s state=%s link=%d pan=%.1f tilt=%.1f fan=%d sig=%d "
                  "rx_ok=%lu rx_bad=%lu drop=%lu targets=%lu uart_reinit=%lu up=%lu",
                  kFirmwareVersion, state_name(ctrl_.state), ctrl_.link_up ? 1 : 0,
                  static_cast<double>(pan_.angle), static_cast<double>(tilt_.angle), fan_on_ ? 1 : 0,
                  hal_.fan_signal() ? 1 : 0, static_cast<unsigned long>(stats_.rx_ok),
                  static_cast<unsigned long>(stats_.rx_bad), static_cast<unsigned long>(reader_.dropped()),
                  static_cast<unsigned long>(stats_.targets), static_cast<unsigned long>(stats_.uart_reinit),
                  static_cast<unsigned long>((now - boot_ms_) / 1000));
}

void Firmware::handle_command(char* text, uint32_t now, char* reply, size_t cap) {
    const char* w[8];
    size_t l[8];
    int n = proto::split(text, w, l, 8);
    if (n < 0) {
        std::snprintf(reply, cap, "ERR too many arguments");
        return;
    }
    if (n == 0) {
        std::snprintf(reply, cap, "ERR empty");
        return;
    }
    char cmd[24];
    size_t clen = l[0] < sizeof(cmd) - 1 ? l[0] : sizeof(cmd) - 1;
    for (size_t i = 0; i < clen; ++i) {
        char ch = w[0][i];
        cmd[i] = (ch >= 'A' && ch <= 'Z') ? static_cast<char>(ch - 'A' + 'a') : ch;
    }
    cmd[clen] = '\0';
    auto is = [&](const char* name) { return std::strcmp(cmd, name) == 0; };
    char a[24];

    if (is("help")) {
        std::snprintf(reply, cap, "OK %s", kHelp);
        return;
    }
    if (is("cal") || is("test")) {
        ctrl_.start_test(now, is("cal") ? kCalTimeoutMs : kTestTimeoutMs);
        ensure_attached();
        std::snprintf(reply, cap, "OK test mode (tracking paused). 'end' to resume");
        return;
    }
    if (is("end")) {
        ctrl_.end_test(now);
        std::snprintf(reply, cap, "OK tracking resumed");
        return;
    }
    if (is("fan")) {
        float seconds = 2;
        if (n > 1 && !parse_finite(w[1], l[1], &seconds)) {
            std::snprintf(reply, cap, "ERR seconds must be a finite number");
            return;
        }
        float ms = clamp(seconds * 1000.0f, 0.0f, static_cast<float>(kFanTestMaxMs));
        hal_.fan_force(static_cast<int32_t>(ms));
        float shown = seconds < kFanTestMaxMs / 1000.0f ? seconds : kFanTestMaxMs / 1000.0f;
        std::snprintf(reply, cap, "OK fan forced on for %.1fs (max %ds)", static_cast<double>(shown),
                      static_cast<int>(kFanTestMaxMs / 1000));
        return;
    }
    if (is("center")) {
        ctrl_.start_test(now);
        ensure_attached();
        pan_.move_to(pan_.center());
        tilt_.move_to(tilt_.center());
        std::snprintf(reply, cap, "OK centering");
        return;
    }
    if (is("pan") || is("tilt")) {
        Axis& axis = is("pan") ? pan_ : tilt_;
        float angle;
        if (n < 2) {
            std::snprintf(reply, cap, "ERR missing angle");
            return;
        }
        if (!parse_finite(w[1], l[1], &angle)) {
            std::snprintf(reply, cap, "ERR angle must be a finite number");
            return;
        }
        ctrl_.start_test(now);
        ensure_attached();
        axis.move_to(angle);
        std::snprintf(reply, cap, "OK %s -> %.1f (limits %.0f..%.0f)", cmd, static_cast<double>(axis.goal),
                      static_cast<double>(axis.minimum()), static_cast<double>(axis.maximum()));
        return;
    }
    if (is("sweep")) {
        Axis* axis = n > 1 ? ctrl_.axis(w[1], l[1]) : nullptr;
        if (!axis) {
            std::snprintf(reply, cap, "ERR usage: sweep pan|tilt");
            return;
        }
        ctrl_.start_test(now);
        ensure_attached();
        ctrl_.set_sweep(*axis);
        std::snprintf(reply, cap, "OK sweeping %s %.0f -> %.0f -> %.0f", axis->name,
                      static_cast<double>(axis->minimum()), static_cast<double>(axis->maximum()),
                      static_cast<double>(axis->center()));
        return;
    }
    if (is("us")) {
        // Raw pulse for finding the mechanical limits; calibration only.
        if (ctrl_.state != State::Test) {
            std::snprintf(reply, cap, "ERR enter 'cal' first");
            return;
        }
        Axis* axis = n > 1 ? ctrl_.axis(w[1], l[1]) : nullptr;
        float pulse;
        if (!axis || n < 3) {
            std::snprintf(reply, cap, "ERR usage: us pan|tilt <microseconds>");
            return;
        }
        if (!parse_finite(w[2], l[2], &pulse)) {
            std::snprintf(reply, cap, "ERR pulse must be a finite number");
            return;
        }
        int index = axis == &pan_ ? 0 : 1;
        if (attached_[index]) hal_.servo_write(axis->gpio(), pulse_round(pulse));
        std::snprintf(reply, cap, "OK %.*s raw pulse %.*sus (not saved)", static_cast<int>(l[1]), w[1],
                      static_cast<int>(l[2]), w[2]);
        return;
    }
    if (is("set")) {
        if (n < 4) {
            std::snprintf(reply, cap, "ERR usage: set <pan|tilt> <key> <value>");
            return;
        }
        float value;
        if (!parse_finite(w[3], l[3], &value)) {
            std::snprintf(reply, cap, "ERR value must be a finite number");
            return;
        }
        Axis* axis = ctrl_.axis(w[1], l[1]);
        if (!axis) {
            std::snprintf(reply, cap, "ERR unknown axis %.*s", static_cast<int>(l[1]), w[1]);
            return;
        }
        AxisKey key;
        if (!axis_key_from_name(w[2], l[2], &key) || key == AxisKey::Gpio) {
            std::snprintf(reply, cap, "ERR unknown key %.*s", static_cast<int>(l[2]), w[2]);
            return;
        }
        AxisConfig config = axis->config();
        config.set(key, value);
        const char* why = "invalid";
        if (!axis->configure(config, &why)) {
            std::snprintf(reply, cap, "ERR %s: %s", axis->name, why);
            return;
        }
        write_servos();
        std::snprintf(reply, cap, "OK %s.%s=%s (run 'save' to keep)", axis->name, axis_key_name(key),
                      num(value, a, sizeof(a)));
        return;
    }
    if (is("save")) {
        save_calibration(reply, cap);
        return;
    }
    if (is("reset-cal")) {
        hal_.storage_erase();
        pan_.configure(kPanDefaults);
        tilt_.configure(kTiltDefaults);
        write_servos();
        std::snprintf(reply, cap, "OK calibration reset to defaults");
        return;
    }
    if (is("show")) {
        size_t used = static_cast<size_t>(std::snprintf(reply, cap, "OK"));
        for (Axis* axis : axes_) {
            AxisConfig c = axis->config();
            char s[6][16];
            int written = std::snprintf(
                reply + used, cap - used,
                " %s={'gpio': %d, 'direction': %d, 'min': %s, 'center': %s, 'max': %s, "
                "'pulse_0_us': %s, 'pulse_180_us': %s, 'trim_us': %s}",
                axis->name, c.gpio, axis->direction(), num(c.min, s[0], 16), num(c.center, s[1], 16),
                num(c.max, s[2], 16), num(c.pulse_0_us, s[3], 16), num(c.pulse_180_us, s[4], 16),
                num(c.trim_us, s[5], 16));
            if (written < 0) break;
            used += static_cast<size_t>(written);
            if (used >= cap) break;
        }
        return;
    }
    if (is("bootsel")) {
        pending_bootsel_ = true;
        std::snprintf(reply, cap, "OK rebooting into BOOTSEL (USB drive RPI-RP2); fan off, servos released");
        return;
    }
    std::snprintf(reply, cap, "ERR unknown command %s ('help')", cmd);
}

void Firmware::save_calibration(char* reply, size_t cap) {
    CalRecord rec;
    encode_calibration(pan_.config(), tilt_.config(), &rec);
    if (hal_.storage_write(reinterpret_cast<const uint8_t*>(&rec), sizeof(rec))) {
        std::snprintf(reply, cap, "OK saved to flash");
    } else {
        std::snprintf(reply, cap, "ERR flash write failed");
    }
}

void Firmware::attach(int index) {
    Axis& axis = *axes_[index];
    hal_.servo_attach(axis.gpio(), pulse_round(axis.pulse_us()));
    attached_[index] = true;
}

void Firmware::ensure_attached() {
    for (int i = 0; i < 2; ++i) {
        if (!attached_[i]) attach(i);
    }
}

void Firmware::write_servos() {
    for (int i = 0; i < 2; ++i) {
        if (attached_[i]) hal_.servo_write(axes_[i]->gpio(), pulse_round(axes_[i]->pulse_us()));
    }
}

void Firmware::detach_all() {
    for (int i = 0; i < 2; ++i) {
        if (attached_[i]) {
            hal_.servo_detach(axes_[i]->gpio());
            attached_[i] = false;
        }
    }
}

void Firmware::safe_shutdown() {
    hal_.fan_kill();
    detach_all();
}

void Firmware::observe_fan() {
    bool on = hal_.fan_on();
    if (on != fan_on_) {
        fan_on_ = on;
        log("fan %s", on ? "ON" : "OFF");
    }
}

void Firmware::feed(uint32_t now) {
    if (core1_stalled_) return;  // let the watchdog reset us
    if (!core1_.alive(now, hal_.core1_alive())) {
        core1_stalled_ = true;
        hal_.fan_kill();
        log("fan core stalled: fan off, watchdog reset follows");
        return;
    }
    if (wdt_enabled_) hal_.watchdog_feed();
}

void Firmware::wait(uint32_t ms) {
    uint32_t end = hal_.now_ms() + ms;
    for (uint32_t now = hal_.now_ms(); ticks_diff(end, now) > 0; now = hal_.now_ms()) {
        observe_fan();
        feed(now);
        hal_.sleep_ms(10);
    }
}

void Firmware::start() {
    // Watchdog first, fed (only while core1 lives) during the waits below.
    hal_.watchdog_enable(kWatchdogMs);
    wdt_enabled_ = true;
    wait(kBootDelayMs);
    for (int i = 0; i < 2; ++i) {
        axes_[i]->angle = axes_[i]->center();
        attach(i);
        if (i == 0) wait(kAttachGapMs);
    }
    ctrl_.attached(hal_.now_ms());
    log("servos attached at center; ready");
}

void Firmware::loop_once() {
    if (halted_) return;
    uint32_t now = hal_.now_ms();
    feed(now);
    observe_fan();
    read_uart(now);
    read_usb(now);
    if (halted_) return;  // "bootsel" (only returns in the host fakes)
    if (ctrl_.tick(now)) write_servos();
    if (ctrl_.state == State::Relaxed) {
        detach_all();
    } else if (!attached_[0] && ctrl_.state != State::Boot) {
        ensure_attached();
    }
    char event[64];
    while (ctrl_.pop_event(event, sizeof(event))) log("%s", event);
}

void Firmware::run() {
    start();
    for (;;) {
        loop_once();
        hal_.sleep_ms(kLoopSleepMs);
    }
}

}  // namespace h2wake::pico
