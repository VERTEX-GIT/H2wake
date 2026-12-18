// H2WAKE Pico firmware -- hardware layer and entry point (Pico H RP2040 or Pico 2 RP2350).
//
//     +------------------------------------------------------------------+
//     |  THIS RUNS ON THE PICO (RP2040/RP2350), NOT ON THE PI 4B.        |
//     |  Flash h2wake_pico.uf2 via BOOTSEL (BOOTSEL drive).              |
//     +------------------------------------------------------------------+
//
// core0: UART0 (GP0 TX / GP1 RX, 115200 8N1, RX interrupt -> ring buffer),
//        USB CDC console, H packets, fan GP17 (20 kHz PWM), servo PWM (GP14 pan / GP15
//        tilt), controller, watchdog, flash calibration.
// core1: OLED status panel on I2C0 (GP4 SDA / GP5 SCL, GP3 RES), nothing else.
#include <cstring>

#include "core.hpp"
#include "hardware/clocks.h"
#include "hardware/flash.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/irq.h"
#include "hardware/pwm.h"
#include "hardware/sync.h"
#include "hardware/uart.h"
#include "hardware/watchdog.h"
#include "oled.hpp"
#include "pico/bootrom.h"
#include "pico/flash.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"

using namespace h2wake::pico;

namespace {

constexpr uint32_t kFanOffLevel = kFanActiveLevel ? 0u : 1u;
constexpr uint32_t kCalFlashOffset = PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE;
constexpr uint32_t kPwmWrap = 19999;  // 1 us ticks -> 20 ms (50 Hz)
static_assert(kServoPwmHz == 50, "kPwmWrap assumes 50 Hz");


// Fault/stop path: take GP17 away from the PWM block and drive the OFF level
// straight from SIO.  Register writes only (safe from flash-less code).
void __not_in_flash_func(fan_off_now)() {
    if (kFanOffLevel) {
        sio_hw->gpio_set = 1u << kFanGpio;
    } else {
        sio_hw->gpio_clr = 1u << kFanGpio;
    }
    sio_hw->gpio_oe_set = 1u << kFanGpio;
    io_bank0_hw->io[kFanGpio].ctrl = GPIO_FUNC_SIO;
}

// Fan PWM on GP17: kFanPwmHz carrier, duty 100 % (ON) or 0 % (OFF).
uint32_t g_fan_pwm_wrap = 0;

uint16_t fan_pwm_level(bool on) {
    const bool high = on ? kFanActiveLevel != 0 : kFanOffLevel != 0;
    return static_cast<uint16_t>(high ? g_fan_pwm_wrap + 1 : 0);  // wrap+1 = always high
}

// ---------------------------------------------------------------------
// core1: OLED status panel
// ---------------------------------------------------------------------

SnapshotChannel g_snapshot;             // written by core0 only
volatile uint32_t g_display_alive = 0;  // written by core1 only
volatile uint32_t g_display_addr = 0;   // written by core1 only

class PicoOledBus final : public OledBus {
public:
    bool begin() override {
        if (kOledResetGpio >= 0) {
            // Reset pulse before every (re)initialisation; then RES stays high.
            gpio_init(kOledResetGpio);
            gpio_set_dir(kOledResetGpio, GPIO_OUT);
            gpio_put(kOledResetGpio, false);
            sleep_ms(kOledResetMs);
            gpio_put(kOledResetGpio, true);
            sleep_ms(kOledResetMs);
        }
        if (started_) i2c_deinit(i2c0);
        i2c_init(i2c0, kOledI2cHz);
        gpio_set_function(kOledSdaGpio, GPIO_FUNC_I2C);
        gpio_set_function(kOledSclGpio, GPIO_FUNC_I2C);
        gpio_pull_up(kOledSdaGpio);
        gpio_pull_up(kOledSclGpio);
        started_ = true;
        return true;
    }
    bool write(uint8_t address, const uint8_t* data, size_t len) override {
        // ~90 us per byte at 100 kHz; generous margin, but a stuck bus can
        // never hang core1.
        uint timeout_us = 5000u + static_cast<uint>(len) * 200u;
        int n = i2c_write_timeout_us(i2c0, address, data, len, false, timeout_us);
        return n == static_cast<int>(len);
    }

private:
    bool started_ = false;
};

PicoOledBus g_oled_bus;
OledTask g_oled_task(g_oled_bus);

void core1_main() {
    // Lets flash_safe_execute() on core0 park this core while flash is written.
    multicore_lockout_victim_init();
    OledTask& task = g_oled_task;
    for (;;) {
        task.poll(to_ms_since_boot(get_absolute_time()), g_snapshot);
        g_display_addr = task.address();
        g_display_alive = g_display_alive + 1;
        sleep_ms(kOledPollMs);
    }
}

// ---------------------------------------------------------------------
// UART0 RX: interrupt -> single-producer/single-consumer ring
// ---------------------------------------------------------------------

constexpr uint32_t kRxRingSize = 1024;  // power of two
uint8_t g_rx_ring[kRxRingSize];
volatile uint32_t g_rx_head = 0;  // written by the IRQ
volatile uint32_t g_rx_tail = 0;  // written by core0 main loop
volatile uint32_t g_rx_error = 0;

// TX producer runs on core0. IRQ is the only consumer; no waiting for FIFO space.
constexpr uint32_t kTxSize = 2048;
uint8_t tx_bytes[kTxSize];
volatile uint32_t tx_head = 0, tx_tail = 0, tx_drops = 0;

void __not_in_flash_func(uart_rx_irq)() {
    while (tx_tail != tx_head && uart_is_writable(uart0)) {
        uart_get_hw(uart0)->dr = tx_bytes[tx_tail % kTxSize];
        tx_tail = tx_tail + 1;
    }
    if (tx_tail == tx_head) uart_set_irqs_enabled(uart0, true, false);
    while (uart_is_readable(uart0)) {
        uint32_t dr = uart_get_hw(uart0)->dr;
        uint8_t byte = static_cast<uint8_t>(dr & 0xFF);
        if (dr & 0xF00u) {  // framing / parity / break / overrun
            g_rx_error = 1;
            byte = 0xFF;  // poisons the current line, LineReader drops it
        }
        uint32_t head = g_rx_head;
        if (head - g_rx_tail >= kRxRingSize) {
            g_rx_error = 1;  // ring full: byte lost
            continue;
        }
        g_rx_ring[head & (kRxRingSize - 1)] = byte;
        __dmb();
        g_rx_head = head + 1;
    }
}

void uart_setup() {
    irq_set_enabled(UART0_IRQ, false);
    uart_init(uart0, kUartBaud);
    uart_set_format(uart0, 8, 1, UART_PARITY_NONE);
    uart_set_hw_flow(uart0, false, false);
    uart_set_fifo_enabled(uart0, true);
    gpio_set_function(kUartTxGpio, GPIO_FUNC_UART);
    gpio_set_function(kUartRxGpio, GPIO_FUNC_UART);
    gpio_pull_up(kUartRxGpio);  // idle-high if the Pi wire is unplugged (no break storm)
    tx_tail = tx_head;
    g_rx_tail = g_rx_head;
    g_rx_error = 0;
    irq_set_exclusive_handler(UART0_IRQ, uart_rx_irq);
    irq_set_enabled(UART0_IRQ, true);
    uart_set_irqs_enabled(uart0, true, false);
}

// ---------------------------------------------------------------------
// Flash calibration sector
// ---------------------------------------------------------------------

struct FlashJob {
    bool erase_only;
    uint8_t page[FLASH_PAGE_SIZE];
};

void __not_in_flash_func(flash_job)(void* param) {
    auto* job = static_cast<FlashJob*>(param);
    flash_range_erase(kCalFlashOffset, FLASH_SECTOR_SIZE);
    if (!job->erase_only) flash_range_program(kCalFlashOffset, job->page, FLASH_PAGE_SIZE);
}

// ---------------------------------------------------------------------
// Servo PWM: 1 us resolution, 50 Hz
// ---------------------------------------------------------------------

bool g_servo_attached[30];

void servo_pin_release(int gpio) {
    // Output LOW = no pulses = servo limp, and no floating input.
    gpio_init(gpio);
    gpio_put(gpio, false);
    gpio_set_dir(gpio, GPIO_OUT);
}

class PicoHal final : public Hal {
public:
    uint32_t now_ms() override { return to_ms_since_boot(get_absolute_time()); }
    void sleep_ms(uint32_t ms) override { ::sleep_ms(ms); }

    void fan_init_off() override {
        // main() already drove GP17 OFF via SIO.  Start the PWM slice at the
        // OFF duty first, then hand the pin over, so it never glitches ON.
        const uint32_t sys_hz = clock_get_hz(clk_sys);
        g_fan_pwm_wrap = sys_hz / kFanPwmHz - 1;  // 150 MHz -> 7499
        const uint slice = pwm_gpio_to_slice_num(kFanGpio);
        const uint chan = pwm_gpio_to_channel(kFanGpio);
        pwm_config cfg = pwm_get_default_config();
        pwm_config_set_clkdiv(&cfg, 1.0f);
        pwm_config_set_wrap(&cfg, static_cast<uint16_t>(g_fan_pwm_wrap));
        pwm_init(slice, &cfg, false);
        pwm_set_chan_level(slice, chan, fan_pwm_level(false));
        pwm_set_enabled(slice, true);
        gpio_set_function(kFanGpio, GPIO_FUNC_PWM);
    }
    void fan_write(bool on) override {
        pwm_set_gpio_level(kFanGpio, fan_pwm_level(on));
    }

    void display_publish(const DisplaySnapshot& snapshot) override { g_snapshot.publish(snapshot); }
    uint32_t display_alive() override { return g_display_alive; }
    uint8_t display_address() override { return static_cast<uint8_t>(g_display_addr); }

    int uart_read(uint8_t* buf, size_t cap) override {
        if (g_rx_error) {
            g_rx_error = 0;
            return -1;
        }
        size_t n = 0;
        uint32_t tail = g_rx_tail;
        uint32_t head = g_rx_head;
        __dmb();
        while (tail != head && n < cap) buf[n++] = g_rx_ring[tail++ & (kRxRingSize - 1)];
        g_rx_tail = tail;
        return static_cast<int>(n);
    }
    void uart_write(const char* data, size_t len) override {
        uint32_t head = tx_head;
        if (len > kTxSize - (head - tx_tail)) {
            tx_drops = tx_drops + 1;
            return;
        }
        for (size_t i = 0; i < len; ++i) tx_bytes[(head + i) % kTxSize] = data[i];
        __dmb();
        tx_head = head + len;
        uart_set_irqs_enabled(uart0, true, true);
        irq_set_pending(UART0_IRQ);
    }
    void uart_reinit() override {
        irq_set_enabled(UART0_IRQ, false);
        uart_set_irqs_enabled(uart0, false, false);
        uart_deinit(uart0);
        uart_setup();
    }

    int usb_read(uint8_t* buf, size_t cap) override {
        size_t n = 0;
        while (n < cap) {
            int ch = stdio_getchar_timeout_us(0);
            if (ch < 0) break;
            buf[n++] = static_cast<uint8_t>(ch);
        }
        return static_cast<int>(n);
    }
    void usb_write(const char* data, size_t len) override {
        if (stdio_usb_connected()) stdio_put_string(data, static_cast<int>(len), false, true);
    }

    void servo_attach(int gpio, uint32_t pulse_us) override {
        uint slice = pwm_gpio_to_slice_num(gpio);
        uint chan = pwm_gpio_to_channel(gpio);
        bool slice_running = false;
        for (int other = 0; other < 30; ++other) {
            if (other != gpio && g_servo_attached[other] && pwm_gpio_to_slice_num(other) == slice) {
                slice_running = true;
            }
        }
        if (!slice_running) {
            pwm_config cfg = pwm_get_default_config();
            pwm_config_set_clkdiv(&cfg, static_cast<float>(clock_get_hz(clk_sys)) / 1e6f);
            pwm_config_set_wrap(&cfg, kPwmWrap);
            pwm_init(slice, &cfg, false);
            pwm_set_chan_level(slice, chan ^ 1u, 0);  // sibling channel silent
        }
        pwm_set_chan_level(slice, chan, static_cast<uint16_t>(pulse_us));
        gpio_set_function(gpio, GPIO_FUNC_PWM);
        if (!slice_running) pwm_set_enabled(slice, true);
        g_servo_attached[gpio] = true;
    }
    void servo_write(int gpio, uint32_t pulse_us) override {
        if (!g_servo_attached[gpio]) return;
        pwm_set_gpio_level(gpio, static_cast<uint16_t>(pulse_us));
    }
    void servo_detach(int gpio) override {
        uint slice = pwm_gpio_to_slice_num(gpio);
        pwm_set_gpio_level(gpio, 0);
        servo_pin_release(gpio);
        g_servo_attached[gpio] = false;
        bool other = false;
        for (int g = 0; g < 30; ++g) {
            if (g_servo_attached[g] && pwm_gpio_to_slice_num(g) == slice) other = true;
        }
        if (!other) pwm_set_enabled(slice, false);
    }

    void watchdog_enable(uint32_t timeout_ms) override { ::watchdog_enable(timeout_ms, true); }
    void watchdog_feed() override { watchdog_update(); }
    bool watchdog_caused_reboot() override { return ::watchdog_caused_reboot(); }

    bool storage_read(uint8_t* buf, size_t len) override {
        std::memcpy(buf, reinterpret_cast<const void*>(XIP_BASE + kCalFlashOffset), len);
        return true;
    }
    bool storage_write(const uint8_t* data, size_t len) override {
        if (len > FLASH_PAGE_SIZE) return false;
        static FlashJob job;
        job.erase_only = false;
        std::memset(job.page, 0xFF, sizeof(job.page));
        std::memcpy(job.page, data, len);
        if (flash_safe_execute(flash_job, &job, 200) != PICO_OK) return false;
        return std::memcmp(reinterpret_cast<const void*>(XIP_BASE + kCalFlashOffset), data, len) == 0;
    }
    bool storage_erase() override {
        static FlashJob job;
        job.erase_only = true;
        return flash_safe_execute(flash_job, &job, 200) == PICO_OK;
    }

    void reboot_bootsel() override {
        flush();
        reset_usb_boot(0, 0);
    }
    void reset() override {
        flush();
        watchdog_reboot(0, 0, 0);
        for (;;) tight_loop_contents();
    }

private:
    static void flush() {
        for (int i = 0; tx_head != tx_tail && i < 200; ++i) ::sleep_ms(1);
        uart_tx_wait_blocking(uart0);
        stdio_flush();
        ::sleep_ms(50);  // let USB CDC drain
    }
};

void release_all_outputs() {
    fan_off_now();
    servo_pin_release(14);
    servo_pin_release(15);
}

}  // namespace

// Any fault (also panic(): its breakpoint faults without a debugger) on
// either core: fan off for good, servos limp, reset after kRestartDelayMs.
// Any fault (also panic(): its breakpoint faults without a debugger).
//   core0: fan off, servos limp, reset after kRestartDelayMs.
//   core1: only the display is lost -- park the core; core0 keeps control
//          and reports "display core stalled".
extern "C" void __not_in_flash_func(isr_hardfault)() {
    if (sio_hw->cpuid != 0) {
        for (;;) __asm volatile("wfi");
    }
    fan_off_now();
    sio_hw->gpio_clr = (1u << 14) | (1u << 15);
    // Servo pins back to SIO (LOW): direct register writes, no flash code.
    io_bank0_hw->io[14].ctrl = GPIO_FUNC_SIO;
    io_bank0_hw->io[15].ctrl = GPIO_FUNC_SIO;
    sio_hw->gpio_oe_set = (1u << 14) | (1u << 15) | (1u << kFanGpio);
    // Reboot via the watchdog after kRestartDelayMs (logged at the next boot as
    // "previous reset was caused by the watchdog").
    ::watchdog_enable(kRestartDelayMs, false);
    for (;;) fan_off_now();
}

int main() {
    // 1) Fan output OFF before anything else (stdio, clocks for USB, ...).
    gpio_init(kFanGpio);
    gpio_put(kFanGpio, kFanOffLevel);
    gpio_set_dir(kFanGpio, GPIO_OUT);
    // Servo pins LOW until the staggered attach.
    servo_pin_release(14);
    servo_pin_release(15);

    // 2) OLED panel on core1 (display only; core0 never waits for it).
    multicore_launch_core1(core1_main);

    // 3) Consoles.
    stdio_init_all();  // USB CDC only (stdio UART disabled in CMake)
    uart_setup();

    static PicoHal hal;
    static Firmware firmware(hal);
    firmware.run();  // never returns
    release_all_outputs();
    return 0;
}
