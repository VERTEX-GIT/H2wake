#include "fan_signal.hpp"

#include <chrono>
#include <stdexcept>
#include <string>

#include "log.hpp"

#if H2WAKE_HAVE_LGPIO
#include <lgpio.h>
#endif

namespace h2wake {

static double monotonic() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

#if H2WAKE_HAVE_LGPIO
namespace {
class LgpioOutput : public GpioOutput {
public:
    explicit LgpioOutput(int pin) : pin_(pin) {
        chip_ = lgGpiochipOpen(0);
        if (chip_ < 0) throw std::runtime_error(std::string("gpiochip0: ") + lguErrorText(chip_));
        int rc = lgGpioClaimOutput(chip_, 0, pin_, 0);
        if (rc < 0) {
            lgGpiochipClose(chip_);
            throw std::runtime_error("GPIO" + std::to_string(pin_) + ": " + lguErrorText(rc));
        }
    }
    ~LgpioOutput() override {
        lgGpioWrite(chip_, pin_, 0);
        lgGpioFree(chip_, pin_);
        lgGpiochipClose(chip_);
    }
    void set(bool high) override { lgGpioWrite(chip_, pin_, high ? 1 : 0); }

private:
    int chip_ = -1, pin_;
};
}  // namespace

std::unique_ptr<GpioOutput> open_gpio_output(int pin) { return std::make_unique<LgpioOutput>(pin); }
#else
std::unique_ptr<GpioOutput> open_gpio_output(int) {
    throw std::runtime_error("built without lgpio: rebuild with -DH2WAKE_WITH_LGPIO=ON "
                             "(sudo apt install liblgpio-dev)");
}
#endif

FanSignal::FanSignal(std::unique_ptr<GpioOutput> output, std::function<double()> clock,
                     bool start_thread)
    : output_(std::move(output)), clock_(clock ? std::move(clock) : monotonic) {
    output_->set(false);
    if (start_thread) thread_ = std::thread(&FanSignal::run, this);
}

FanSignal::~FanSignal() {
    stopping_ = true;
    if (thread_.joinable()) thread_.join();
    std::lock_guard<std::mutex> lock(mu_);
    level_ = false;
    output_->set(false);
}

void FanSignal::update(bool active) {
    {
        std::lock_guard<std::mutex> lock(mu_);
        active_until_ = active ? clock_() + kHold : 0;
    }
    if (!active) step();
}

void FanSignal::step() {
    std::lock_guard<std::mutex> lock(mu_);
    double now = clock_();
    if (now < active_until_) {
        if (next_toggle_ < 0 || now >= next_toggle_) {
            level_ = !level_;
            output_->set(level_);
            next_toggle_ = now + kHalfPeriod;
        }
    } else if (next_toggle_ >= 0 || level_) {
        level_ = false;
        output_->set(false);
        next_toggle_ = -1;
    }
}

bool FanSignal::beating() const {
    std::lock_guard<std::mutex> lock(mu_);
    return next_toggle_ >= 0;
}

void FanSignal::run() {
    while (!stopping_) {
        try {
            step();
        } catch (const std::exception& e) {
            LOG_E("h2wake.fan", "heartbeat error: %s", e.what());
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}

}  // namespace h2wake
