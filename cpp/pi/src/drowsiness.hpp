// Eye aspect ratio and drowsiness decision.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>

#include "face_geometry.hpp"

namespace h2wake {

inline constexpr std::array<int, 6> kLeftEye = {362, 385, 387, 263, 373, 380};
inline constexpr std::array<int, 6> kRightEye = {33, 160, 158, 133, 153, 144};

enum class Status { NoFace, InvalidEar, Drowsy, EyesClosed, OneEyeClosed, Awake, AiError, NoCamera };

inline const char* status_name(Status s) {
    switch (s) {
        case Status::NoFace: return "NO FACE";
        case Status::InvalidEar: return "INVALID EAR";
        case Status::Drowsy: return "DROWSY";
        case Status::EyesClosed: return "EYES CLOSED";
        case Status::OneEyeClosed: return "ONE EYE CLOSED";
        case Status::Awake: return "AWAKE";
        case Status::AiError: return "AI ERROR";
        case Status::NoCamera: return "NO CAMERA";
    }
    return "?";
}

// Eye points in pixels.
inline std::array<face::Point, 6> eye_points(const std::vector<face::Point>& lm,
                                             const std::array<int, 6>& idx, int w, int h) {
    std::array<face::Point, 6> p{};
    for (int i = 0; i < 6; ++i) p[i] = {lm[idx[i]].x * w, lm[idx[i]].y * h};
    return p;
}

inline double ear(const std::array<face::Point, 6>& e) {
    auto d = [](face::Point a, face::Point b) { return std::hypot(double(a.x - b.x), double(a.y - b.y)); };
    double horizontal = d(e[0], e[3]);
    if (horizontal < 1e-6) return std::numeric_limits<double>::quiet_NaN();
    return (d(e[1], e[5]) + d(e[2], e[4])) / (2 * horizontal);
}

inline double ear_of(const std::vector<face::Point>& lm, const std::array<int, 6>& idx, int w, int h) {
    return ear(eye_points(lm, idx, w, h));
}

struct Assessment {
    Status status = Status::NoFace;
    double closed_duration = 0;
    bool drowsy() const { return status == Status::Drowsy; }
};

// Optional open-eye calibration, run without an output link. Discard blinks
// and report a suggestion only; never overwrite a user's configuration.
class EarCalibration {
    std::array<double, 40> samples_{};
    size_t used_ = 0;
public:
    std::optional<double> add(double left, double right) {
        if (!std::isfinite(left) || !std::isfinite(right)) return {};
        double low = std::min(left, right);
        if (low < .12 || std::max(left, right) > .55) return {};
        samples_[used_++] = low;
        if (used_ != samples_.size()) return {};
        used_ = 0;
        std::sort(samples_.begin(), samples_.end());
        return .70 * (samples_[19] + samples_[20]) / 2;
    }
};

// An episode survives brief observation loss. Only observed closed intervals
// count toward the alarm. A missing observation always silences the fan.
class DrowsinessDetector {
public:
    DrowsinessDetector(double threshold = .20, double drowsy_time = 1.5, double max_gap = .5)
        : threshold_(threshold), drowsy_time_(drowsy_time), max_gap_(max_gap) {}
    void reset() {
        duration_ = 0;
        new_event_ = false;
        last_ = missing_ = open_since_ = -1;
        left_ = right_ = was_closed_ = false;
    }
    double threshold() const { return threshold_; }
    bool new_episode() const { return new_event_; }
    Assessment no_face(double now) { return missing(now, Status::NoFace); }

    Assessment update(double left, double right, double now) {
        if (!std::isfinite(left) || !std::isfinite(right))
            return missing(now, Status::InvalidEar);
        if (last_ >= 0 && (now < last_ || now - last_ > max_gap_)) reset();
        if (missing_ >= 0 && now - missing_ > .200001) reset();
        new_event_ = false;
        left_ = left < threshold_ + (left_ ? .03 : 0);
        right_ = right < threshold_ + (right_ ? .03 : 0);
        const bool closed = left_ && right_;
        if (closed) {
            if (was_closed_ && missing_ < 0) duration_ += now - last_;
            open_since_ = -1;
        } else {
            duration_ = 0;
            if (left_ || right_ || left < threshold_ + .03 || right < threshold_ + .03)
                open_since_ = -1;
            else {
                if (open_since_ < 0) open_since_ = now;
                if (now - open_since_ >= .5) latched_ = false;
            }
        }
        last_ = now;
        missing_ = -1;
        was_closed_ = closed;
        if (!closed) return {(left_ || right_) ? Status::OneEyeClosed : Status::Awake, 0};
        if (duration_ + 1e-9 < drowsy_time_) return {Status::EyesClosed, duration_};
        new_event_ = !latched_;
        latched_ = true;
        return {Status::Drowsy, duration_};
    }

private:
    Assessment missing(double now, Status status) {
        if (missing_ < 0) missing_ = now;
        if (now - missing_ > .200001) reset();
        open_since_ = -1;
        new_event_ = false;
        return {status, 0};
    }
    double threshold_, drowsy_time_, max_gap_;
    double duration_ = 0, last_ = -1, missing_ = -1, open_since_ = -1;
    bool left_ = false, right_ = false, was_closed_ = false;
    bool latched_ = false, new_event_ = false;
};

}  // namespace h2wake
