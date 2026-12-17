// Eye aspect ratio and drowsiness decision (same rules as drowsiness.py).
#pragma once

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

class DrowsinessDetector {
public:
    DrowsinessDetector(double threshold = 0.20, double drowsy_time = 1.5, double max_gap = 0.5)
        : threshold_(threshold), drowsy_time_(drowsy_time), max_gap_(max_gap) {}

    void reset() { closed_since_.reset(); }
    double threshold() const { return threshold_; }

    Assessment no_face(double now) {
        gap(now);
        closed_since_.reset();
        return {Status::NoFace, 0};
    }

    Assessment update(double left, double right, double now) {
        gap(now);
        if (!std::isfinite(left) || !std::isfinite(right)) {
            closed_since_.reset();
            return {Status::InvalidEar, 0};
        }
        bool lc = left < threshold_, rc = right < threshold_;
        if (lc && rc) {
            if (!closed_since_) closed_since_ = now;
            double duration = now - *closed_since_;
            return {duration >= drowsy_time_ ? Status::Drowsy : Status::EyesClosed, duration};
        }
        closed_since_.reset();
        return {(lc || rc) ? Status::OneEyeClosed : Status::Awake, 0};
    }

private:
    void gap(double now) {
        if (previous_ && now - *previous_ > max_gap_) closed_since_.reset();
        previous_ = now;
    }
    double threshold_, drowsy_time_, max_gap_;
    std::optional<double> closed_since_, previous_;
};

}  // namespace h2wake
