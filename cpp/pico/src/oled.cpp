// H2WAKE status panel (core1).  See oled.hpp.
#include "oled.hpp"

#include <cstdio>
#include <cstring>

#include "font8x8.hpp"

// Optional always-on face image (Arduino/Adafruit header, 128x64, 1 bpp).
// Off by default (status screen); cmake -DH2WAKE_OLED_FACE=ON shows the face.
#if defined(H2WAKE_PICO_DEVICE) && defined(H2WAKE_OLED_FACE_ON) && defined(__has_include)
#if __has_include("OLED_128x64.h")
#ifndef PROGMEM
#define PROGMEM
#endif
#include "OLED_128x64.h"
#define H2WAKE_OLED_FACE 1
#endif
#endif

namespace h2wake::pico {

void fb_clear(uint8_t* fb) { std::memset(fb, 0, kOledBufferSize); }

void fb_pixel(uint8_t* fb, int x, int y, bool on) {
    if (x < 0 || y < 0 || x >= kOledWidth || y >= kOledHeight) return;
    uint8_t& byte = fb[(y >> 3) * kOledWidth + x];
    uint8_t bit = static_cast<uint8_t>(1u << (y & 7));
    byte = on ? static_cast<uint8_t>(byte | bit) : static_cast<uint8_t>(byte & ~bit);
}

bool fb_get(const uint8_t* fb, int x, int y) {
    if (x < 0 || y < 0 || x >= kOledWidth || y >= kOledHeight) return false;
    return (fb[(y >> 3) * kOledWidth + x] >> (y & 7)) & 1u;
}

void fb_text(uint8_t* fb, const char* text, int x, int y) {
    for (; *text; ++text, x += 8) {
        int ch = static_cast<unsigned char>(*text);
        if (ch < 32 || ch > 127) ch = 127;  // framebuf.text does the same
        const uint8_t* glyph = &kFont8x8[(ch - 32) * 8];
        for (int col = 0; col < 8; ++col) {
            uint8_t bits = glyph[col];
            for (int row = 0; row < 8; ++row) {
                if (bits & (1u << row)) fb_pixel(fb, x + col, y + row, true);
            }
        }
    }
}

void status_lines(const DisplaySnapshot& s, char lines[6][kOledMaxChars + 1]) {
    const size_t cap = kOledMaxChars + 1;  // snprintf truncates to 16 chars like text[:16]
    const char* link = s.link == LinkView::Online ? "ONLINE" : s.link == LinkView::Lost ? "LOST" : "WAIT";
    if (s.bad) std::snprintf(lines[0], cap, "H2WAKE ERR:%u", unsigned(s.bad));
    else std::snprintf(lines[0], cap, "H2WAKE");
    std::snprintf(lines[1], cap, "UART: %s", link);
    std::snprintf(lines[2], cap, "%s", display_label(s.code));
    std::snprintf(lines[3], cap, "FAN: %s", s.fan ? "ON" : "OFF");
    std::snprintf(lines[4], cap, "TRACK: %s", s.tracking ? "ON" : "HOLD");
    std::snprintf(lines[5], cap, "DROWSY: %lu", static_cast<unsigned long>(s.count > 999999 ? 999999 : s.count));
}

void fb_bitmap(uint8_t* fb, const uint8_t* bitmap, int w, int h) {
    const int stride = (w + 7) / 8;
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            if (bitmap[y * stride + x / 8] & (0x80u >> (x & 7))) fb_pixel(fb, x, y, true);
        }
    }
}

bool oled_face_available() {
#ifdef H2WAKE_OLED_FACE
    return true;
#else
    return false;
#endif
}

void render_status(const DisplaySnapshot& s, uint8_t* fb) {
    char lines[6][kOledMaxChars + 1];
    status_lines(s, lines);
    fb_clear(fb);
    for (int i = 0; i < 6; ++i) fb_text(fb, lines[i], 0, i * 10);
}

bool OledPanel::command(OledBus& bus, const uint8_t* bytes, size_t n) {
    uint8_t buf[17];
    if (n > sizeof(buf) - 1) return false;
    buf[0] = 0x00;  // control byte: commands follow
    std::memcpy(buf + 1, bytes, n);
    return bus.write(address_, buf, n + 1);
}

bool OledPanel::flush(OledBus& bus) {
    static const uint8_t window[] = {0x21, 0, kOledWidth - 1, 0x22, 0, kOledHeight / 8 - 1};
    if (!command(bus, window, sizeof(window))) return false;
    tx_[0] = 0x40;  // control byte: display data follows (one transaction, like writevto)
    return bus.write(address_, tx_, sizeof(tx_));
}

bool OledPanel::init(OledBus& bus, OledController controller) {
    controller_ = controller;
    address_ = 0;
    if (!bus.begin()) return false;
    static const uint8_t nop[] = {0x00, 0xE3};  // harmless NOP command: ACK = present
    uint8_t found = 0;
    if (kOledAddress) {
        if (bus.write(kOledAddress, nop, sizeof(nop))) found = kOledAddress;
    } else {
        static const uint8_t candidates[] = {0x3C, 0x3D};
        for (uint8_t candidate : candidates) {
            if (bus.write(candidate, nop, sizeof(nop))) {
                found = candidate;
                break;
            }
        }
    }
    if (!found) return false;  // "I2C OLED not found"
    address_ = found;

    // Same sequence as oled_status.py.
    static const uint8_t a[] = {0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40};
    static const uint8_t b[] = {0x20, 0x00, 0xA1, 0xC8, 0xDA, 0x12, 0x81, 0x80};
    static const uint8_t pump[] = {0x8D, 0x14};
    static const uint8_t c[] = {0xD9, 0x22, 0xDB, 0x34, 0xA4, 0xA6, 0x2E};
    static const uint8_t on[] = {0xAF};
    bool ok = command(bus, a, sizeof(a)) && command(bus, b, sizeof(b)) &&
              (controller != OledController::SSD1306 || command(bus, pump, sizeof(pump))) &&
              command(bus, c, sizeof(c));
    if (ok) {
        fb_clear(tx_ + 1);
        ok = flush(bus) && command(bus, on, sizeof(on));
    }
    if (!ok) address_ = 0;
    return ok;
}

bool OledPanel::show(OledBus& bus, const DisplaySnapshot& s) {
#ifdef H2WAKE_OLED_FACE
    (void)s;
    fb_clear(tx_ + 1);
    fb_bitmap(tx_ + 1, reinterpret_cast<const uint8_t*>(oled_face_bitmap), kOledWidth, kOledHeight);
#else
    render_status(s, tx_ + 1);
#endif
    return flush(bus);
}

void OledTask::poll(uint32_t now_ms, const SnapshotChannel& channel) {
    DisplaySnapshot latest;
    if (channel.read(&latest)) {  // writer racing us every time: keep the last one
        current_ = latest;
        has_current_ = true;
    }
    // Controller changed ("oled ssd1306"): re-initialise right away.
    if (ready_ && has_current_ && current_.controller != panel_.controller()) {
        ready_ = false;
        has_attempt_ = false;
    }
    if (!ready_ && (!has_attempt_ || ticks_diff(now_ms, last_attempt_) >= kOledRetryMs)) {
        has_attempt_ = true;
        last_attempt_ = now_ms;
        ++attempts_;
        ready_ = panel_.init(bus_, has_current_ ? current_.controller : kOledDefaultController);
        has_displayed_ = false;
    }
    if (ready_ && has_current_ && (!has_displayed_ || current_ != displayed_)) {
        if (panel_.show(bus_, current_)) {
            displayed_ = current_;
            has_displayed_ = true;
            ++frames_;
        } else {
            ready_ = false;  // I2C error: re-init after kOledRetryMs
        }
    }
}

}  // namespace h2wake::pico
