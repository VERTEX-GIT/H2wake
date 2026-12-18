// H2WAKE status panel (core1): 128x64 SSD1309/SSD1306 over I2C.
// Port of pico/oled_status.py on main.  Hardware-free: the I2C bus is behind
// `OledBus` (RP2040 implementation in main.cpp, a fake in the tests).
#pragma once

#include <cstddef>
#include <cstdint>

#include "core.hpp"

namespace h2wake::pico {

constexpr int kOledWidth = 128;
constexpr int kOledHeight = 64;
constexpr size_t kOledBufferSize = kOledWidth * kOledHeight / 8;  // 1024
constexpr int kOledMaxChars = 16;

// MONO_VLSB framebuffer helpers (same layout and font as MicroPython framebuf).
void fb_clear(uint8_t* fb);
void fb_pixel(uint8_t* fb, int x, int y, bool on);
bool fb_get(const uint8_t* fb, int x, int y);
void fb_text(uint8_t* fb, const char* text, int x, int y);  // like FrameBuffer.text, 8x8 glyphs

// The six status lines, each at most 16 characters.
void status_lines(const DisplaySnapshot& s, char lines[6][kOledMaxChars + 1]);
// Full screen: lines at y = 0, 10, ..., 50.
void render_status(const DisplaySnapshot& s, uint8_t* fb);
// Adafruit drawBitmap() layout: row-major, (w+7)/8 bytes per row, MSB = left pixel.
void fb_bitmap(uint8_t* fb, const uint8_t* bitmap, int w, int h);
// True when the device build shows the face image (-DH2WAKE_OLED_FACE=ON, cpp/pico/src/OLED_128x64.h):
// the panel then shows that image all the time instead of the status lines.
bool oled_face_available();

class OledBus {
public:
    virtual ~OledBus() = default;
    virtual bool begin() = 0;  // (re)initialise the I2C peripheral and pins
    // One I2C write transaction (start, address, data, stop) with a timeout.
    virtual bool write(uint8_t address, const uint8_t* data, size_t len) = 0;
};

class OledPanel {
public:
    // Probes 0x3C/0x3D (or kOledAddress), sends the init sequence, clears
    // the screen and turns the display on.
    bool init(OledBus& bus, OledController controller);
    bool show(OledBus& bus, const DisplaySnapshot& s);
    uint8_t address() const { return address_; }
    OledController controller() const { return controller_; }
    const uint8_t* framebuffer() const { return tx_ + 1; }

private:
    bool command(OledBus& bus, const uint8_t* bytes, size_t n);
    bool flush(OledBus& bus);

    uint8_t address_ = 0;
    OledController controller_ = kOledDefaultController;
    uint8_t tx_[1 + kOledBufferSize] = {};  // 0x40 data prefix + framebuffer
};

// run_display() from oled_status.py, one iteration per call (every 125 ms).
class OledTask {
public:
    explicit OledTask(OledBus& bus) : bus_(bus) {}
    void poll(uint32_t now_ms, const SnapshotChannel& channel);
    bool ready() const { return ready_; }
    uint8_t address() const { return ready_ ? panel_.address() : 0; }
    uint32_t init_attempts() const { return attempts_; }
    uint32_t frames() const { return frames_; }
    const OledPanel& panel() const { return panel_; }

private:
    OledBus& bus_;
    OledPanel panel_;
    bool ready_ = false;
    bool has_attempt_ = false;
    uint32_t last_attempt_ = 0;
    bool has_current_ = false;
    DisplaySnapshot current_;
    bool has_displayed_ = false;
    DisplaySnapshot displayed_;
    uint32_t attempts_ = 0;
    uint32_t frames_ = 0;
};

}  // namespace h2wake::pico
