// Control logic (control thread, core 1): inference result -> drowsiness ->
// one Pico state packet (servos, fan on DROWSY, OLED), plus the safe state on
// any failure (state N: fan off, servos stop tracking).
// Rendering is separate (draw) so the logic is testable headless.
#pragma once

#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "config.hpp"
#include "drowsiness.hpp"
#include "inference.hpp"

namespace h2wake {

class PicoOut {
public:
    virtual ~PicoOut() = default;
    virtual void send_state(char code, bool face, double x, double y, uint32_t count, bool force) = 0;
    virtual void poll() = 0;
};

// Protocol 4 state code for a status (NO CAMERA / AI ERROR -> N: fan off).
char state_code(Status s);

struct View {
    Status status = Status::NoFace;
    double left_ear = NAN, right_ear = NAN, closed = 0;
    bool face = false;
    std::vector<face::Point> landmarks;
    cv::Rect box;
    std::string message;  // NO CAMERA / AI ERROR detail
};

class Monitor {
public:
    Monitor(const Settings& settings, PicoOut* pico);

    View on_output(const InferenceOutput& out, double now);
    // No new output this tick: check camera / inference health.
    View on_idle(double now, double camera_age, const std::string& camera_error,
                 double ai_busy_for, bool ai_ready, const std::string& ai_error);
    void set_safe(const std::string& reason);
    void stop();  // sends S (Pico: fan off, OLED STOPPED)

    const std::string& safe_reason() const { return safe_reason_; }
    bool warning_active() const { return warning_active_; }
    int drowsy_events() const { return drowsy_events_; }
    double fps() const { return fps_; }

private:
    void set_drowsy(bool drowsy);
    void send(char code, bool face, double x, double y, bool force = false);

    Settings settings_;
    PicoOut* pico_;
    DrowsinessDetector detector_;
    std::string safe_reason_;
    bool warning_active_ = false;
    int drowsy_events_ = 0;
    double last_sample_ = -1;
    double previous_time_ = -1, fps_ = 0;
};

void draw(cv::Mat& frame, const View& view, double fps, const std::string& footer, double ear_threshold);
void draw_message(cv::Mat& frame, const View& view, const std::string& footer);

}  // namespace h2wake
