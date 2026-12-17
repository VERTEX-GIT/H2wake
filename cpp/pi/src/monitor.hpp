// Control logic (control thread, core 1): inference result -> drowsiness ->
// fan heartbeat / Pico tracking, plus the safe state on any failure.
// Rendering is separate (draw) so the logic is testable headless.
#pragma once

#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "config.hpp"
#include "drowsiness.hpp"
#include "inference.hpp"

namespace h2wake {

class FanOut {
public:
    virtual ~FanOut() = default;
    virtual void update(bool drowsy) = 0;
    virtual bool beating() const = 0;
};

class TrackOut {
public:
    virtual ~TrackOut() = default;
    virtual void send_target(double x, double y) = 0;
    virtual void send_no_face(bool force) = 0;
    virtual void poll() = 0;
    virtual std::string describe() const = 0;
};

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
    Monitor(const Settings& settings, FanOut* fan, TrackOut* tracker);

    View on_output(const InferenceOutput& out, double now);
    // No new output this tick: check camera / inference health.
    View on_idle(double now, double camera_age, const std::string& camera_error,
                 double ai_busy_for, bool ai_ready, const std::string& ai_error);
    void set_safe(const std::string& reason);

    const std::string& safe_reason() const { return safe_reason_; }
    bool warning_active() const { return warning_active_; }
    int drowsy_events() const { return drowsy_events_; }
    double fps() const { return fps_; }

private:
    void set_drowsy(bool drowsy);

    Settings settings_;
    FanOut* fan_;
    TrackOut* tracker_;
    DrowsinessDetector detector_;
    std::string safe_reason_;
    bool warning_active_ = false;
    int drowsy_events_ = 0;
    double previous_time_ = -1, fps_ = 0;
};

void draw(cv::Mat& frame, const View& view, double fps, const std::string& footer, double ear_threshold);
void draw_message(cv::Mat& frame, const View& view, const std::string& footer);

}  // namespace h2wake
