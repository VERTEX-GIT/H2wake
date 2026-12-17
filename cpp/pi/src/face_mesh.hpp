// Face Landmarker (MediaPipe models) on ONNX Runtime, with ROI tracking.
#pragma once

#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "face_geometry.hpp"

namespace h2wake {

struct FaceResult {
    bool face = false;
    std::vector<face::Point> landmarks;  // image-normalised, 478 points
    float presence = 0;
    bool detector_ran = false;
};

// Interface so the control loop can be tested with a fake.
class Landmarker {
public:
    virtual ~Landmarker() = default;
    virtual FaceResult process(const cv::Mat& bgr) = 0;  // 8-bit BGR frame
    virtual void reset_tracking() = 0;
};

struct FaceMeshOptions {
    std::string model_dir = "models";
    int threads = 2;                 // ONNX Runtime intra-op threads
    bool spin = false;               // busy-wait threads (lower latency, more CPU)
    float min_detection = 0.6f;      // same thresholds as the Python version
    float min_presence = 0.6f;
};

class FaceMesh : public Landmarker {
public:
    explicit FaceMesh(const FaceMeshOptions& options);
    ~FaceMesh() override;
    FaceResult process(const cv::Mat& bgr) override;
    void reset_tracking() override { tracking_ = false; }

private:
    bool detect(const cv::Mat& rgb, face::Roi* roi);
    bool landmarks(const cv::Mat& rgb, const face::Roi& roi, FaceResult* out);

    struct Impl;
    std::unique_ptr<Impl> impl_;
    FaceMeshOptions options_;
    std::vector<face::Anchor> anchors_;
    face::Roi roi_;
    bool tracking_ = false;
    cv::Mat rgb_, det_small_, det_u8_, det_f32_, lm_u8_, lm_f32_;
};

}  // namespace h2wake
