// Device view (3D model beside the camera image).
#include <cstdlib>
#include <string>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "check.hpp"
#include "device_view.hpp"

using namespace h2wake;

namespace {
// Pixels that differ between two renders.
int changed(const cv::Mat& a, const cv::Mat& b) {
    cv::Mat d, g;
    cv::absdiff(a, b, d);
    cv::cvtColor(d, g, cv::COLOR_BGR2GRAY);
    return cv::countNonZero(g > 20);
}
}  // namespace

TEST(device_view_draws_the_model_and_follows_pan_tilt) {
    DeviceView view;
    std::string err;
    CHECK(view.load(std::string(H2WAKE_SOURCE_DIR) + "/twin/assets", &err));
    if (!view.loaded()) return;
    DevicePose p;
    p.valid = true;
    cv::Mat centre, panned, tilted, fan;
    view.render(p, 360, 480, &centre);
    CHECK_EQ(centre.cols, 360);
    CHECK_EQ(centre.rows, 480);
    // The model covers a good part of the panel.
    cv::Mat bg(centre.size(), centre.type(), cv::Scalar(242, 238, 236)), d;
    CHECK(changed(centre, bg) > 360 * 480 / 10);
    p.pan = 130;
    view.render(p, 360, 480, &panned);
    CHECK(changed(centre, panned) > 2000);
    p.pan = 90;
    p.tilt = 110;
    view.render(p, 360, 480, &tilted);
    CHECK(changed(centre, tilted) > 1000);
    p.fan = true;
    view.render(p, 360, 480, &fan);
    CHECK(changed(tilted, fan) > 200);
    if (const char* out = std::getenv("H2WAKE_DEVICE_VIEW_PNG")) {
        cv::Mat row;
        cv::hconcat(std::vector<cv::Mat>{centre, panned, fan}, row);
        cv::imwrite(out, row);
    }
}

TEST(device_view_missing_assets_reports_error) {
    DeviceView view;
    std::string err;
    CHECK(!view.load("/nonexistent", &err));
    CHECK(!err.empty());
}
