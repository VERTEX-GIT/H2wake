// Settings: defaults < h2wake.conf ([h2wake] section, same file as the
// Python app) < command-line options.
#pragma once

#include <optional>
#include <string>
#include <vector>

namespace h2wake {

struct Settings {
    std::string camera = "auto";  // auto | csi | USB index
    bool pi_direct = false;       // drive Pi 4B hardware instead of UART
    std::string pico_port;        // e.g. /dev/serial0; empty = no tracking
    double ear_threshold = 0.20;
    double drowsy_time = 1.5;
    // Height of the camera above the fan axis (mm; the build: ~115).  The head
    // is then aimed so the fan axis, not the camera, points at the face.
    // 0 = centre the face in the image (original behaviour).
    double fan_aim_offset = 0;
    double inference_timeout = 3.0;
    double max_frame_age = 0.30;
    double camera_timeout = 2.0;
    bool calibrate_ear = false;
    bool headless = false;
    std::string log_dir = "logs";
    std::string log_level = "INFO";
    // C++ only
    std::string model_dir = "models";
    int threads = 2;              // ONNX Runtime threads (cores 2-3)
    bool pin_cores = true;        // pin capture/control/inference to cores
    bool spin = false;            // ORT busy-wait (lower latency, more CPU/heat)
    std::string config_path = "h2wake.conf";
};

struct ParseResult {
    Settings settings;
    std::vector<std::string> problems;
    bool help = false;
};

std::vector<std::string> load_ini(const std::string& path, Settings* s);
std::vector<std::string> validate(const Settings& s);
ParseResult parse_args(int argc, const char* const* argv, const std::string& default_config);
const char* usage();

}  // namespace h2wake
