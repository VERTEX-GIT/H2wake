// TEST button: full diagonal sweep of the head, then back to the centre.
//
//   centre -> (left, top) -> (right, bottom) -> (left, top) -> centre, "end"
//
// "left/right/top/bottom" are the camera's own directions: with the firmware
// "direction" flag (+1: a larger pan angle turns the camera to its right, a
// larger tilt angle pitches it down; -1: the reverse) they map to the min or
// max limit of each axis.  Both axes move together along straight lines.
// The Pico's "pan <deg>" / "tilt <deg>" test commands are streamed every
// kStepS; the firmware moves test goals at 15 deg/s, so the sweep runs a bit
// below that.  While the Pico is in TEST it ignores face targets.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace h2wake {

struct SweepLimits {
    double pan_min = 30, pan_center = 90, pan_max = 150;
    double tilt_min = 50, tilt_center = 90, tilt_max = 130;
    int pan_dir = 1, tilt_dir = 1;
};

class SweepTest {
public:
    static constexpr double kSpeedDps = 14;  // firmware test moves: 15 deg/s
    static constexpr double kStepS = 0.1;
    static constexpr double kSettleS = 1.0;  // at the centre before "end"

    void start(const SweepLimits& lim, double pan_now, double tilt_now, double now) {
        double left = lim.pan_dir > 0 ? lim.pan_min : lim.pan_max;
        double right = lim.pan_dir > 0 ? lim.pan_max : lim.pan_min;
        double top = lim.tilt_dir > 0 ? lim.tilt_min : lim.tilt_max;
        double bottom = lim.tilt_dir > 0 ? lim.tilt_max : lim.tilt_min;
        pts_ = {{pan_now, tilt_now}, {left, top}, {right, bottom}, {left, top}, {lim.pan_center, lim.tilt_center}};
        times_ = {0};
        for (size_t i = 1; i < pts_.size(); ++i) {
            double d = std::max(std::fabs(pts_[i].pan - pts_[i - 1].pan), std::fabs(pts_[i].tilt - pts_[i - 1].tilt));
            times_.push_back(times_.back() + d / kSpeedDps);
        }
        t0_ = now;
        next_ = now;
        active_ = true;
        ended_ = false;
    }
    void cancel() { active_ = false; }
    bool active() const { return active_; }
    double duration() const { return times_.empty() ? 0 : times_.back() + kSettleS; }
    double progress(double now) const {
        return active_ && duration() > 0 ? std::clamp((now - t0_) / duration(), 0.0, 1.0) : 0;
    }

    // Commands to send now (empty most calls).  Ends with "end".
    std::vector<std::string> tick(double now) {
        std::vector<std::string> out;
        if (!active_ || now < next_) return out;
        next_ = now + kStepS;
        double t = now - t0_;
        if (t >= times_.back() + kSettleS) {
            out.push_back("end");
            active_ = false;
            ended_ = true;
            return out;
        }
        Pt p = at(std::min(t, times_.back()));
        char buf[32];
        std::snprintf(buf, sizeof buf, "pan %.1f", p.pan);
        out.push_back(buf);
        std::snprintf(buf, sizeof buf, "tilt %.1f", p.tilt);
        out.push_back(buf);
        return out;
    }

private:
    struct Pt {
        double pan, tilt;
    };
    Pt at(double t) const {
        for (size_t i = 1; i < pts_.size(); ++i) {
            if (t <= times_[i]) {
                double span = times_[i] - times_[i - 1];
                double a = span > 0 ? (t - times_[i - 1]) / span : 1;
                return {pts_[i - 1].pan + a * (pts_[i].pan - pts_[i - 1].pan),
                        pts_[i - 1].tilt + a * (pts_[i].tilt - pts_[i - 1].tilt)};
            }
        }
        return pts_.back();
    }

    std::vector<Pt> pts_;
    std::vector<double> times_;
    double t0_ = 0, next_ = 0;
    bool active_ = false, ended_ = false;
};

}  // namespace h2wake
