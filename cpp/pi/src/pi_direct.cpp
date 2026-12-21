#include "pi_direct.hpp"

#include <stdexcept>

#if defined(__linux__)
#include "core.hpp"
#include "oled.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <linux/gpio.h>
#include <linux/i2c-dev.h>
#include <fcntl.h>
#include <mutex>
#include <string>
#include <sys/ioctl.h>
#include <thread>
#include <unistd.h>
#endif

namespace h2wake {
#if defined(__linux__)
namespace {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

class Fd {
public:
    explicit Fd(int fd = -1) : fd_(fd) {}
    ~Fd() { if (fd_ >= 0) ::close(fd_); }
    Fd(const Fd&) = delete;
    Fd& operator=(const Fd&) = delete;
    int get() const { return fd_; }
private:
    int fd_;
};

void require(bool ok, const char* what) {
    if (!ok) throw std::runtime_error(std::string(what) + ": " + std::strerror(errno));
}

int request_fan() {
    Fd chip(::open("/dev/gpiochip0", O_RDONLY | O_CLOEXEC));
    require(chip.get() >= 0, "Pi direct: open /dev/gpiochip0");
    gpio_v2_line_request req{};
    req.offsets[0] = 17;
    req.num_lines = 1;
    req.config.flags = GPIO_V2_LINE_FLAG_OUTPUT;
    req.config.num_attrs = 1;
    req.config.attrs[0].attr.id = GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES;
    req.config.attrs[0].mask = 1;
    std::strcpy(req.consumer, "h2wake-fan");
    require(::ioctl(chip.get(), GPIO_V2_GET_LINE_IOCTL, &req) == 0, "Pi direct: request BCM17");
    return req.fd;
}

std::filesystem::path pwm_chip() {
    if (const char* path = std::getenv("H2WAKE_PWM_CHIP")) return path;
    std::error_code ec;
    for (const auto& chip : std::filesystem::directory_iterator("/sys/class/pwm", ec)) {
        const auto dev = std::filesystem::canonical(chip.path() / "device", ec);
        if (!ec && dev.filename() == "fe20c000.pwm") return chip.path();
    }
    throw std::runtime_error("Pi direct: Pi 4B hardware PWM missing. Enable dtoverlay=pwm-2chan.");
}

class Pwm {
public:
    explicit Pwm(std::filesystem::path path) : path_(std::move(path)) {
        set("enable", 0);
        set("duty_cycle", 0);
        set("period", 20000000);
    }
    ~Pwm() { off(); }
    void pulse(uint32_t us) {
        if (us != pulse_) {
            set("duty_cycle", us * 1000);
            pulse_ = us;
        }
        if (!enabled_) {
            set("enable", 1);
            enabled_ = true;
        }
    }
    void off() noexcept {
        if (!enabled_) return;
        try { set("enable", 0); enabled_ = false; } catch (...) {}
    }
private:
    void set(const char* field, uint32_t value) {
        const auto file = path_ / field;
        std::ofstream out(file);
        out << value << '\n';
        out.close();
        if (!out) throw std::runtime_error("Pi direct: cannot write " + file.string() +
                                          " (see docs/PI4_DIRECT.md)");
    }

    std::filesystem::path path_;
    uint32_t pulse_ = 0;
    bool enabled_ = false;
};

class I2cBus : public pico::OledBus {
public:
    I2cBus() : fd_(::open("/dev/i2c-1", O_RDWR | O_CLOEXEC)) {
        if (begin()) {
            ::ioctl(fd_.get(), I2C_TIMEOUT, 5);
            ::ioctl(fd_.get(), I2C_RETRIES, 0);
        }
    }
    bool begin() override { return fd_.get() >= 0; }
    bool write(uint8_t address, const uint8_t* data, size_t len) override {
        return begin() && ::ioctl(fd_.get(), I2C_SLAVE, address) == 0 &&
               ::write(fd_.get(), data, len) == static_cast<ssize_t>(len);
    }
private:
    Fd fd_;
};

class Direct : public PicoOut, private pico::Hal {
public:
    Direct() {
        if (!bus_.begin()) std::fprintf(stderr, "[H2WAKE] Pi direct: /dev/i2c-1 unavailable; OLED disabled\n");
        try {
            display_thread_ = std::thread([this] { display_loop(); });
            control_thread_ = std::thread([this] { control_loop(); });
        } catch (...) {
            stop_.store(true);
            if (display_thread_.joinable()) display_thread_.join();
            throw;
        }
    }
    ~Direct() override {
        stop_.store(true);
        control_thread_.join();
        display_thread_.join();
    }

    void send_state(char code, bool face, double x, double y, uint32_t count, bool) override {
        if (failed_.load()) return;
        if (!proto::valid_state_code(code) || (!face && code != 'S')) code = 'N';
        face = face && code != 'S' && code != 'N';
        const auto offset = [](double v) {
            if (!std::isfinite(v)) return 0;
            return static_cast<int>(std::lround(std::clamp(v, -1.0, 1.0) * proto::kTargetMax));
        };
        std::lock_guard<std::mutex> lock(input_mutex_);
        input_ = {code, face, offset(x), offset(y), std::min(count, proto::kMaxCount)};
        input_ms_ = now_ms();
        pending_ = true;
    }
    void poll() override {}

private:
    uint32_t now_ms() override {
        return static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - start_).count());
    }
    void sleep_ms(uint32_t ms) override { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
    void fan_init_off() override { fan_write(false); }
    void fan_write(bool on) override {
        gpio_v2_line_values values{};
        values.mask = 1;
        values.bits = on ? 1 : 0;
        require(::ioctl(fan_.get(), GPIO_V2_LINE_SET_VALUES_IOCTL, &values) == 0, "Pi direct: write BCM17");
    }
    void display_publish(const pico::DisplaySnapshot& snapshot) override {
        std::lock_guard<std::mutex> lock(display_mutex_);
        display_ = snapshot;
    }
    uint32_t display_alive() override { return display_alive_.load(); }
    uint8_t display_address() override { return display_address_.load(); }
    int uart_read(uint8_t*, size_t) override { return 0; }
    void uart_write(const char*, size_t) override {}
    void uart_reinit() override {}
    int usb_read(uint8_t*, size_t) override { return 0; }
    void usb_write(const char*, size_t) override {}
    void servo_attach(int gpio, uint32_t us) override { servo_write(gpio, us); }
    void servo_write(int gpio, uint32_t us) override { servo(gpio).pulse(us); }
    void servo_detach(int gpio) override { servo(gpio).off(); }
    void watchdog_enable(uint32_t) override {}
    void watchdog_feed() override {}
    bool watchdog_caused_reboot() override { return false; }
    bool storage_read(uint8_t*, size_t) override { return false; }
    bool storage_write(const uint8_t*, size_t) override { return false; }
    bool storage_erase() override { return false; }
    void reboot_bootsel() override {}
    void reset() override {}

    Pwm& servo(int gpio) { return gpio == pico::kPanDefaults.gpio ? pan_ : tilt_; }

    void control_loop() {
        try {
            pico::Firmware firmware(*this);
            if (!stop_.load()) firmware.start();
            while (!stop_.load()) {
                proto::HostState state;
                uint32_t received = 0;
                bool pending = false;
                {
                    std::lock_guard<std::mutex> lock(input_mutex_);
                    pending = pending_;
                    if (pending) {
                        state = input_;
                        received = input_ms_;
                        pending_ = false;
                    }
                }
                if (pending && now_ms() - received < static_cast<uint32_t>(pico::kLinkTimeoutMs)) {
                    firmware.controller().on_packet(received);
                    firmware.handle_state(state, received);
                }
                firmware.loop_once();
                std::this_thread::sleep_for(2ms);
            }
            firmware.safe_shutdown();
        } catch (const std::exception& error) {
            failed_.store(true);
            std::fprintf(stderr, "[H2WAKE] %s\n", error.what());
        }
        try { fan_write(false); } catch (...) {}
        pan_.off();
        tilt_.off();
        if (failed_.load()) {
            pico::DisplaySnapshot status;
            status.code = 'S';
            display_publish(status);
        }
    }

    void display_loop() {
        pico::OledPanel panel;
        pico::DisplaySnapshot last;
        bool shown = false;
        auto retry_at = Clock::now();
        while (!stop_.load()) {
            ++display_alive_;
            pico::DisplaySnapshot status;
            {
                std::lock_guard<std::mutex> lock(display_mutex_);
                status = display_;
            }
            if (!display_address_.load() && bus_.begin() && Clock::now() >= retry_at) {
                panel.init(bus_, status.controller);
                display_address_.store(panel.address());
                shown = false;
                retry_at = Clock::now() + 2s;
            }
            if (display_address_.load() && (!shown || status != last)) {
                shown = panel.show(bus_, status, "PI");
                if (shown) last = status;
                else display_address_.store(0);
            }
            std::this_thread::sleep_for(125ms);
        }
    }

    Clock::time_point start_ = Clock::now();
    Fd fan_{request_fan()};
    std::filesystem::path chip_ = pwm_chip();
    Pwm pan_{chip_ / "pwm0"};
    Pwm tilt_{chip_ / "pwm1"};
    I2cBus bus_;
    std::atomic<bool> stop_{false};
    std::atomic<bool> failed_{false};
    std::mutex input_mutex_;
    proto::HostState input_;
    uint32_t input_ms_ = 0;
    bool pending_ = false;
    std::mutex display_mutex_;
    pico::DisplaySnapshot display_;
    std::atomic<uint32_t> display_alive_{0};
    std::atomic<uint8_t> display_address_{0};
    std::thread display_thread_;
    std::thread control_thread_;
};
}  // namespace
#endif

std::unique_ptr<PicoOut> make_pi_direct() {
#if defined(__linux__)
    return std::make_unique<Direct>();
#else
    throw std::runtime_error("Pi direct is only supported on Raspberry Pi OS (Linux)");
#endif
}
}  // namespace h2wake
