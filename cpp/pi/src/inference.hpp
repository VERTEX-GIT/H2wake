// Inference thread (pinned to cores 2-3): newest camera frame -> mirror ->
// Face Landmarker -> published result.  Old frames are skipped, never queued.
#pragma once

#include <atomic>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/core.hpp>

#include "camera.hpp"
#include "face_mesh.hpp"

namespace h2wake {

struct InferenceOutput {
    double received = -1;  // steady clock, host frame acquisition
    uint64_t seq = 0;          // output counter
    cv::Mat frame;             // mirrored, resized frame the result belongs to
    FaceResult result;
    bool ok = false;           // false: error (see error)
    std::string error;
    double ms = 0;             // inference time
};

using LandmarkerFactory = std::function<std::unique_ptr<Landmarker>()>;

class InferenceWorker {
public:
    InferenceWorker(CameraStream& camera, LandmarkerFactory factory, int width, int height,
                    std::vector<int> cores = {}, std::vector<double> backoff = {1, 2, 5, 10});
    ~InferenceWorker();
    void start();
    void stop();

    bool wait_output(uint64_t after, double timeout, InferenceOutput* out);
    double busy_for() const;          // seconds the current inference has run (0 idle)
    bool ready() const;               // a Landmarker is loaded
    std::string error() const;        // last load/inference error
    int restarts() const;
    double take_average_ms();

private:
    void run();

    CameraStream& camera_;
    LandmarkerFactory factory_;
    int width_, height_;
    std::vector<int> cores_;
    std::vector<double> backoff_;
    mutable std::mutex mu_;
    std::condition_variable cv_;
    InferenceOutput latest_;
    std::string error_;
    int restarts_ = 0;
    double total_ms_ = 0;
    int frames_ = 0;
    std::atomic<bool> ready_{false};
    std::atomic<double> busy_since_{-1};
    std::atomic<bool> stopping_{false};
    std::thread thread_;
};

}  // namespace h2wake
