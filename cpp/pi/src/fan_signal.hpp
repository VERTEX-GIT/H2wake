// Fan heartbeat GPIO to the Pico (port of fan_signal.py), own thread.
#pragma once

#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>

namespace h2wake {

class GpioOutput {
public:
    virtual ~GpioOutput() = default;
    virtual void set(bool high) = 0;
};

// lgpio on the Pi (built with H2WAKE_WITH_LGPIO), otherwise throws.
std::unique_ptr<GpioOutput> open_gpio_output(int bcm_pin);

class FanSignal {
public:
    static constexpr double kHalfPeriod = 0.20;  // rising edge every 0.4 s
    static constexpr double kHold = 0.8;         // stop if update(true) is not repeated

    FanSignal(std::unique_ptr<GpioOutput> output, std::function<double()> clock = nullptr,
              bool start_thread = true);
    ~FanSignal();

    void update(bool active);
    void stop() { update(false); }
    void step();  // one heartbeat tick (thread calls this every 10 ms)
    bool beating() const;
    bool level() const { return level_; }

private:
    void run();
    std::unique_ptr<GpioOutput> output_;
    std::function<double()> clock_;
    mutable std::mutex mu_;
    double active_until_ = 0, next_toggle_ = -1;
    bool level_ = false;
    std::atomic<bool> stopping_{false};
    std::thread thread_;
};

}  // namespace h2wake
