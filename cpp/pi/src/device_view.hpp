// Live 3D view of the device next to the camera image.
//
// The same model as the digital twin (cpp/twin/assets: yoke.obj and frame.obj
// from hardware/H2wake_rev2.0.3mf, geometry.ini), posed with the servo angles
// the Pico reports (STAT pan= tilt=), drawn with a small painter's-algorithm
// renderer on a cv::Mat.  No OpenGL; about 10k triangles.
// World: mm, table top z = 0, pan axis on x = y = 0, +y towards the user, z up.
#pragma once

#include <array>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace h2wake {

struct DevicePose {
    bool valid = false;  // false: no STAT from the Pico yet (drawn at centre, greyed)
    double pan = 90, tilt = 90;
    int pan_dir = 1, tilt_dir = 1;  // firmware "direction" = how the servo is mounted
    bool fan = false;
    std::string state;  // Pico state (TRACKING, HOLD, ...)
    bool test_running = false;  // TEST button: sweep in progress
    double test_progress = 0;   // 0..1
    bool test_ready = false;    // the Pico reported its limits: the button works
};

class DeviceView {
public:
    struct V3 {
        double x = 0, y = 0, z = 0;
    };

    // assets_dir: cpp/twin/assets.  False (and *error) when a file is missing.
    bool load(const std::string& assets_dir, std::string* error);
    bool loaded() const { return loaded_; }

    // Draws into out (resized to width x height, BGR).  Cached: redrawn only
    // when the pose changes.
    void render(const DevicePose& pose, int width, int height, cv::Mat* out);

    // TEST button inside the panel (panel coordinates).
    static cv::Rect test_button(int width, int height) { return {width - 112, height - 54, 100, 42}; }

private:
    struct Part {
        std::vector<V3> v;
        std::vector<std::array<int, 3>> f;
        cv::Scalar color;
    };
    void draw(const DevicePose& pose, cv::Mat& img) const;

    bool loaded_ = false;
    Part yoke_, frame_, box_, webcam_, fan_;
    double pivot_height_ = 191.5, cam_up_ = 115, cam_fwd_ = 10;
    DevicePose last_;
    bool has_last_ = false;
    cv::Mat cache_;
};

}  // namespace h2wake
