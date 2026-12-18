// Camera capture thread (pinned to its own core) with automatic reopen.
//   USB webcam: OpenCV V4L2.   CSI camera: rpicam-vid YUV420 pipe.
#pragma once

#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/core.hpp>

namespace h2wake {

class FrameSource {
public:
    virtual ~FrameSource() = default;
    virtual bool read(cv::Mat& bgr) = 0;  // false = failed read
};

// Throws std::runtime_error with a user-facing message on failure.
using SourceOpener = std::function<std::unique_ptr<FrameSource>(const std::string& selection, int w, int h)>;
std::unique_ptr<FrameSource> open_source(const std::string& selection, int w, int h);
bool csi_camera_present();

class CameraStream {
public:
    static constexpr int kFailsBeforeReopen = 5;

    CameraStream(std::string selection, int width, int height, SourceOpener opener = open_source,
                 std::vector<int> cores = {}, std::vector<double> backoff = {1.0, 2.0, 5.0});
    ~CameraStream();
    void start();
    void stop();

    // Copies the newest frame newer than `after` into *out (waits up to timeout s).
    bool wait_frame(uint64_t after, double timeout, cv::Mat* out, uint64_t* seq, double* received = nullptr);
    double age() const;           // seconds since the last frame (inf if none)
    std::string error() const;
    int reopens() const;

private:
    void run();
    void set_error(const std::string& message);

    std::string selection_;
    int width_, height_;
    SourceOpener opener_;
    std::vector<int> cores_;
    std::vector<double> backoff_;
    mutable std::mutex mu_;
    std::condition_variable cv_;
    cv::Mat latest_;
    uint64_t seq_ = 0;
    double frame_time_ = -1;
    std::string error_;
    int reopens_ = 0;
    bool stopping_ = false;
    std::thread thread_;
};

}  // namespace h2wake
