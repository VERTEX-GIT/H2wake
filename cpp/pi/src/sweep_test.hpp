// TEST button: full diagonal sweep of the head, then back to the centre.
//
//   1. "center": the firmware brings both axes to the centre (its own 15 deg/s
//      test speed) and enters TEST (face targets ignored)
//   2. centre -> (left, top) -> (right, bottom) -> (left, top) -> centre at
//      kSpeedDps, streamed as raw pulses ("us pan <us>", "us tilt <us>") so
//      the firmware's slow test-move speed does not apply
//   3. "end": tracking resumes; the firmware's own angle is the centre again,
//      which is where the head physically is
//
// "left/right/top/bottom" are the camera's own directions: with the firmware
// "direction" flag (+1: a larger pan angle turns the camera to its right, a
// larger tilt angle pitches it down; -1: the reverse) they map to the min or
// max limit of each axis.  Pulses use the same formula as Axis::pulse_us.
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
    double pan_p0 = 1000, pan_p180 = 2000, pan_trim = 0;
    double tilt_p0 = 1000, tilt_p180 = 2000, tilt_trim = 0;
};

class SweepTest {
public:
    static constexpr double kSpeedDps = 90;        // sweep speed (servo limit is ~300 deg/s)
    static constexpr double kCenterSpeedDps = 14;  // firmware "center": 15 deg/s
    static constexpr double kStepS = 0.04;
    static constexpr double kSettleS = 0.3;

    void start(const SweepLimits& lim, double pan_now, double tilt_now, double now) {
        lim_ = lim;
        double left = lim.pan_dir > 0 ? lim.pan_min : lim.pan_max;
        double right = lim.pan_dir > 0 ? lim.pan_max : lim.pan_min;
        double top = lim.tilt_dir > 0 ? lim.tilt_min : lim.tilt_max;
        double bottom = lim.tilt_dir > 0 ? lim.tilt_max : lim.tilt_min;
        Pt c{lim.pan_center, lim.tilt_center};
        pts_ = {c, {left, top}, {right, bottom}, {left, top}, c};
        center_s_ = std::max(std::fabs(pan_now - c.pan), std::fabs(tilt_now - c.tilt)) / kCenterSpeedDps + kSettleS;
        start_ = {pan_now, tilt_now};
        times_ = {0};
        for (size_t i = 1; i < pts_.size(); ++i) {
            double d = std::max(std::fabs(pts_[i].pan - pts_[i - 1].pan), std::fabs(pts_[i].tilt - pts_[i - 1].tilt));
            times_.push_back(times_.back() + d / kSpeedDps);
        }
        t0_ = now;
        next_ = now;
        sent_center_ = false;
        active_ = true;
    }
    void cancel() { active_ = false; }
    bool active() const { return active_; }
    double duration() const { return times_.empty() ? 0 : center_s_ + times_.back() + kSettleS; }
    double progress(double now) const {
        return active_ && duration() > 0 ? std::clamp((now - t0_) / duration(), 0.0, 1.0) : 0;
    }
    // Where the head is being driven (for the device view while sweeping).
    void angles(double now, double* pan, double* tilt) const {
        double t = now - t0_;
        Pt p = t < center_s_ ? lerp(start_, pts_.front(), std::min(1.0, t / std::max(1e-6, center_s_ - kSettleS)))
                             : at(std::min(t - center_s_, times_.back()));
        *pan = p.pan;
        *tilt = p.tilt;
    }

    // Commands to send now (empty most calls).  Ends with "end".
    std::vector<std::string> tick(double now) {
        std::vector<std::string> out;
        if (!active_ || now < next_) return out;
        next_ = now + kStepS;
        double t = now - t0_;
        if (!sent_center_) {
            out.push_back("center");
            sent_center_ = true;
            return out;
        }
        if (t < center_s_) return out;
        t -= center_s_;
        if (t >= times_.back() + kSettleS) {
            out.push_back("end");
            active_ = false;
            return out;
        }
        Pt p = at(std::min(t, times_.back()));
        char buf[40];
        std::snprintf(buf, sizeof buf, "us pan %.0f", pulse(p.pan, lim_.pan_p0, lim_.pan_p180, lim_.pan_trim));
        out.push_back(buf);
        std::snprintf(buf, sizeof buf, "us tilt %.0f", pulse(p.tilt, lim_.tilt_p0, lim_.tilt_p180, lim_.tilt_trim));
        out.push_back(buf);
        return out;
    }

    static double pulse(double angle, double p0, double p180, double trim) {
        return std::clamp(p0 + (p180 - p0) * angle / 180.0 + trim, 500.0, 2500.0);
    }

private:
    struct Pt {
        double pan, tilt;
    };
    static Pt lerp(Pt a, Pt b, double k) { return {a.pan + k * (b.pan - a.pan), a.tilt + k * (b.tilt - a.tilt)}; }
    Pt at(double t) const {
        for (size_t i = 1; i < pts_.size(); ++i) {
            if (t <= times_[i]) {
                double span = times_[i] - times_[i - 1];
                return lerp(pts_[i - 1], pts_[i], span > 0 ? (t - times_[i - 1]) / span : 1);
            }
        }
        return pts_.back();
    }

    SweepLimits lim_;
    std::vector<Pt> pts_;
    std::vector<double> times_;
    Pt start_{90, 90};
    double t0_ = 0, next_ = 0, center_s_ = 0;
    bool active_ = false, sent_center_ = false;
};

}  // namespace h2wake
