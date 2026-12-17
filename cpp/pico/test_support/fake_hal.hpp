// Fake RP2040 for the Pico firmware tests: a millisecond clock, an emulated
// core1 fan loop (runs every simulated millisecond inside sleep_ms), UART/USB
// byte queues, servo PWM records, watchdog and flash storage.
#pragma once

#include <cstring>
#include <deque>
#include <string>
#include <vector>

#include "core.hpp"

namespace h2wake::pico::testing {

struct ServoEvent {
    enum Kind { Attach, Write, Detach } kind;
    int gpio;
    uint32_t pulse_us;
    uint32_t at_ms;
};

class FakeHal : public Hal {
public:
    explicit FakeHal(uint32_t start_ms = 10000) : now_(start_ms), fan_task_(0, start_ms) {}

    // ---- Hal ----
    uint32_t now_ms() override { return now_; }
    void sleep_ms(uint32_t ms) override {
        for (uint32_t i = 0; i < ms; ++i) {
            ++now_;
            if (!core1_stalled) {
                bool on = fan_task_.step(signal_level, now_, shared);
                set_fan_pin(on ? kFanActiveLevel : 1 - kFanActiveLevel);
            }
        }
    }
    void fan_init_off() override {
        calls.push_back("fan_init_off");
        set_fan_pin(1 - kFanActiveLevel);
    }
    void fan_force(int32_t ms) override { fan_request_force(shared, ms); }
    void fan_kill() override {
        shared.kill = 1;
        ++kills;
        set_fan_pin(1 - kFanActiveLevel);
    }
    bool fan_on() override { return shared.on != 0; }
    int fan_signal() override { return signal_level; }
    uint32_t core1_alive() override { return shared.alive; }

    int uart_read(uint8_t* buf, size_t cap) override {
        if (fail_reads > 0) {
            --fail_reads;
            return -1;
        }
        size_t n = 0;
        while (!uart_rx.empty() && n < cap) {
            buf[n++] = uart_rx.front();
            uart_rx.pop_front();
        }
        return static_cast<int>(n);
    }
    void uart_write(const char* data, size_t len) override {
        if (calls.empty() || calls.back() != "uart_write") calls.push_back("uart_write");
        uart_tx.append(data, len);
    }
    void uart_reinit() override { ++uart_reinits; }

    int usb_read(uint8_t* buf, size_t cap) override {
        size_t n = 0;
        while (!usb_rx.empty() && n < cap) {
            buf[n++] = usb_rx.front();
            usb_rx.pop_front();
        }
        return static_cast<int>(n);
    }
    void usb_write(const char* data, size_t len) override { usb_tx.append(data, len); }

    void servo_attach(int gpio, uint32_t pulse) override {
        servo.push_back({ServoEvent::Attach, gpio, pulse, now_});
        calls.push_back("servo_attach");
    }
    void servo_write(int gpio, uint32_t pulse) override { servo.push_back({ServoEvent::Write, gpio, pulse, now_}); }
    void servo_detach(int gpio) override { servo.push_back({ServoEvent::Detach, gpio, 0, now_}); }

    void watchdog_enable(uint32_t ms) override {
        watchdog_ms = ms;
        calls.push_back("watchdog_enable");
    }
    void watchdog_feed() override {
        ++feeds;
        last_feed_ms = now_;
    }
    bool watchdog_caused_reboot() override { return watchdog_reboot_flag; }

    bool storage_read(uint8_t* buf, size_t len) override {
        if (flash.size() < len) return false;
        std::memcpy(buf, flash.data(), len);
        return true;
    }
    bool storage_write(const uint8_t* data, size_t len) override {
        if (flash_fail) return false;
        flash.assign(4096, 0xFF);
        std::memcpy(flash.data(), data, len);
        ++flash_writes;
        return true;
    }
    bool storage_erase() override {
        flash.assign(4096, 0xFF);
        return true;
    }
    void reboot_bootsel() override { ++bootsel; }
    void reset() override { ++resets; }

    // ---- test helpers ----
    void set_fan_pin(int level) {
        fan_pin = level;
        fan_history.push_back(level);
    }
    void send(const char* payload) {
        char out[128];
        size_t n = proto::frame(payload, out, sizeof(out), true);
        uart_rx.insert(uart_rx.end(), out, out + n);
    }
    void send_raw(const std::string& bytes) { uart_rx.insert(uart_rx.end(), bytes.begin(), bytes.end()); }
    void usb_type(const std::string& text) { usb_rx.insert(usb_rx.end(), text.begin(), text.end()); }

    // Framed replies decoded (invalid lines -> "<bad>").
    static std::vector<std::string> decode(const std::string& stream) {
        std::vector<std::string> out;
        size_t start = 0;
        while (start < stream.size()) {
            size_t end = stream.find('\n', start);
            if (end == std::string::npos) end = stream.size();
            std::string line = stream.substr(start, end - start);
            start = end + 1;
            if (line.empty()) continue;
            std::vector<char> buf(line.begin(), line.end());
            buf.push_back('\0');
            char* p = proto::unframe(buf.data(), true);
            out.push_back(p ? std::string(p) : std::string("<bad>"));
        }
        return out;
    }
    std::vector<std::string> uart_lines() const { return decode(uart_tx); }
    std::vector<std::string> usb_lines() const { return decode(usb_tx); }

    uint32_t now_;
    FanShared shared;
    FanTask fan_task_;
    bool core1_stalled = false;
    int signal_level = 0;
    int fan_pin = -1;
    std::vector<int> fan_history;
    std::vector<std::string> calls;

    std::deque<uint8_t> uart_rx, usb_rx;
    std::string uart_tx, usb_tx;
    int fail_reads = 0;
    int uart_reinits = 0;

    std::vector<ServoEvent> servo;

    uint32_t watchdog_ms = 0;
    int feeds = 0;
    uint32_t last_feed_ms = 0;
    bool watchdog_reboot_flag = false;

    std::vector<uint8_t> flash = std::vector<uint8_t>(4096, 0xFF);
    bool flash_fail = false;
    int flash_writes = 0;
    int bootsel = 0;
    int resets = 0;
    int kills = 0;
};

// Run the main loop like Firmware::run() does, for `ms` simulated ms.
inline void run_loop(Firmware& fw, FakeHal& hal, uint32_t ms, uint32_t step = kLoopSleepMs) {
    uint32_t end = hal.now_ + ms;
    while (ticks_diff(end, hal.now_) > 0) {
        fw.loop_once();
        hal.sleep_ms(step);
    }
}

}  // namespace h2wake::pico::testing
