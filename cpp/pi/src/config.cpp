#include "config.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <fstream>
#include <set>

namespace h2wake {
namespace {

std::string trim(const std::string& s) {
    size_t a = s.find_first_not_of(" \t\r\n"), b = s.find_last_not_of(" \t\r\n");
    return a == std::string::npos ? "" : s.substr(a, b - a + 1);
}

std::string lower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return std::tolower(c); });
    return s;
}

bool to_double(const std::string& text, double* out) {
    if (text.empty()) return false;
    char* end = nullptr;
    double v = std::strtod(text.c_str(), &end);
    if (*end) return false;
    *out = v;
    return true;
}

bool to_int(const std::string& text, int* out) {
    if (text.empty()) return false;
    char* end = nullptr;
    long v = std::strtol(text.c_str(), &end, 10);
    if (*end) return false;
    *out = static_cast<int>(v);
    return true;
}

bool to_bool(const std::string& text, bool* out) {
    std::string v = lower(text);
    if (v == "1" || v == "true" || v == "yes" || v == "on") *out = true;
    else if (v == "0" || v == "false" || v == "no" || v == "off" || v.empty()) *out = false;
    else return false;
    return true;
}

bool is_index(const std::string& s) {
    return !s.empty() && std::all_of(s.begin(), s.end(), [](unsigned char c) { return std::isdigit(c); });
}

// Returns an error message, or "" on success.
std::string apply(Settings* s, const std::string& key, const std::string& value) {
    auto bad = [&](const char* what) { return key + ": " + what + " ('" + value + "')"; };
    if (key == "camera") s->camera = value;
    else if (key == "pico_port") s->pico_port = value;
    else if (key == "pi_direct") {
        if (!to_bool(value, &s->pi_direct)) return bad("not a boolean");
    }
    else if (key == "max_frame_age") {
        if (!to_double(value, &s->max_frame_age)) return bad("not a number");
    } else if (key == "ear_threshold") {
        if (!to_double(value, &s->ear_threshold)) return bad("not a number");
    } else if (key == "drowsy_time") {
        if (!to_double(value, &s->drowsy_time)) return bad("not a number");
    } else if (key == "fan_aim_offset") {
        if (!to_double(value, &s->fan_aim_offset)) return bad("not a number");
    } else if (key == "inference_timeout") {
        if (!to_double(value, &s->inference_timeout)) return bad("not a number");
    } else if (key == "camera_timeout") {
        if (!to_double(value, &s->camera_timeout)) return bad("not a number");
    } else if (key == "headless") {
        if (!to_bool(value, &s->headless)) return bad("not a boolean");
    } else if (key == "log_dir") s->log_dir = value;
    else if (key == "log_level") {
        s->log_level = value;
        std::transform(s->log_level.begin(), s->log_level.end(), s->log_level.begin(), ::toupper);
    } else if (key == "model_dir") s->model_dir = value;
    else if (key == "threads") {
        if (!to_int(value, &s->threads)) return bad("not an integer");
    } else if (key == "pin_cores") {
        if (!to_bool(value, &s->pin_cores)) return bad("not a boolean");
    } else if (key == "spin") {
        if (!to_bool(value, &s->spin)) return bad("not a boolean");
    } else return "unknown setting '" + key + "'";
    return "";
}

// Keys of older versions; accepted silently.  "gpio" was the Pi -> Pico GP16
// fan heartbeat, replaced by the fan state in the UART packet (protocol 3).
const std::set<std::string> kPythonOnly = {"model_path", "allow_download", "inference_start_timeout", "gpio"};

}  // namespace

std::vector<std::string> load_ini(const std::string& path, Settings* s) {
    std::vector<std::string> problems;
    std::ifstream in(path);
    if (!in) return problems;  // missing file: defaults
    std::string line, section;
    int number = 0;
    while (std::getline(in, line)) {
        ++number;
        // configparser-style inline comments: " #" or " ;"
        for (const char* marker : {" #", " ;", "\t#", "\t;"}) {
            size_t pos = line.find(marker);
            if (pos != std::string::npos) line = line.substr(0, pos);
        }
        line = trim(line);
        if (line.empty() || line[0] == '#' || line[0] == ';') continue;
        if (line.front() == '[' && line.back() == ']') {
            section = trim(line.substr(1, line.size() - 2));
            continue;
        }
        if (section != "h2wake") continue;
        size_t eq = line.find_first_of("=:");
        if (eq == std::string::npos) {
            problems.push_back(path + ":" + std::to_string(number) + ": expected key = value");
            continue;
        }
        std::string key = lower(trim(line.substr(0, eq)));
        std::replace(key.begin(), key.end(), '-', '_');
        std::string value = trim(line.substr(eq + 1));
        if (kPythonOnly.count(key)) continue;
        std::string error = apply(s, key, value);
        if (!error.empty()) problems.push_back(path + ": " + error);
    }
    return problems;
}

std::vector<std::string> validate(const Settings& s) {
    std::vector<std::string> p;
    if (s.camera != "auto" && s.camera != "csi" && !is_index(s.camera))
        p.push_back("camera must be auto, csi or a USB camera index (0, 1, ...)");
    if (!(s.max_frame_age >= .05 && s.max_frame_age <= 1.0)) p.push_back("max_frame_age must be 0.05..1 s");
    if (!(s.ear_threshold >= 0.05 && s.ear_threshold <= 0.5)) p.push_back("ear_threshold must be between 0.05 and 0.5");
    if (!(s.drowsy_time >= 0.2 && s.drowsy_time <= 10)) p.push_back("drowsy_time must be between 0.2 and 10 seconds");
    if (!(s.fan_aim_offset >= 0 && s.fan_aim_offset <= 300)) p.push_back("fan_aim_offset must be between 0 and 300 mm");
    if (!(s.inference_timeout >= 0.5 && s.inference_timeout <= 30))
        p.push_back("inference_timeout must be between 0.5 and 30 seconds");
    if (!(s.camera_timeout >= 0.5 && s.camera_timeout <= 30))
        p.push_back("camera_timeout must be between 0.5 and 30 seconds");
    if (s.threads < 1 || s.threads > 4) p.push_back("threads must be between 1 and 4");
    static const std::set<std::string> levels = {"DEBUG", "INFO", "WARNING", "ERROR"};
    if (!levels.count(s.log_level)) p.push_back("log_level must be DEBUG, INFO, WARNING or ERROR");
    return p;
}

const char* usage() {
    return "usage: h2wake [options]   (Raspberry Pi 4B app, C++ version)\n"
           "  --config PATH          settings file (default: h2wake.conf in the repo root)\n"
           "  --camera auto|csi|N    camera selection\n"
           "  --pico-port DEV        Pico UART (Pi 4B: /dev/serial0)\n"
           "  --max-frame-age X      reject older frames (seconds, default 0.30)\n"
           "  --ear-threshold X      EAR below this = eye closed (0.05..0.5)\n"
           "  --drowsy-time S        seconds with both eyes closed before DROWSY\n"
           "  --fan-aim-offset MM    camera height above the fan axis (0 = centre the face)\n"
           "  --inference-timeout S  max seconds for one inference\n"
           "  --calibrate-ear        look at camera with eyes open, print threshold and exit (no UART)\n"
           "  --pi-direct            drive fan, hardware PWM and I2C on the Pi 4B\n"
           "  --headless             no preview window\n"
           "  --model-dir DIR        directory with the .onnx models\n"
           "  --threads N            inference threads (1..4, default 2)\n"
           "  --no-pin               do not pin threads to CPU cores\n"
           "  --spin                 ONNX Runtime busy-wait (lower latency, hotter)\n"
           "  --log-dir DIR / --log-level LEVEL\n";
}

ParseResult parse_args(int argc, const char* const* argv, const std::string& default_config) {
    ParseResult r;
    std::string config = default_config;
    // first pass: --config / --help
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--help" || a == "-h") r.help = true;
        if (a == "--config" && i + 1 < argc) config = argv[++i];
    }
    r.settings.config_path = config;
    r.problems = load_ini(config, &r.settings);
    static const std::set<std::string> flags = {"--calibrate-ear", "--pi-direct", "--headless", "--no-pin", "--spin", "--help", "-h"};
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--config") {
            ++i;
            continue;
        }
        if (flags.count(a)) {
            if (a == "--calibrate-ear") r.settings.calibrate_ear = true;
            if (a == "--pi-direct") r.settings.pi_direct = true;
            if (a == "--headless") r.settings.headless = true;
            if (a == "--no-pin") r.settings.pin_cores = false;
            if (a == "--spin") r.settings.spin = true;
            continue;
        }
        if (a.rfind("--", 0) != 0 || i + 1 >= argc) {
            r.problems.push_back("unexpected argument: " + a);
            continue;
        }
        std::string key = a.substr(2);
        std::replace(key.begin(), key.end(), '-', '_');
        std::string error = apply(&r.settings, key, argv[++i]);
        if (!error.empty()) r.problems.push_back(error);
    }
    auto more = validate(r.settings);
    r.problems.insert(r.problems.end(), more.begin(), more.end());
    return r;
}

}  // namespace h2wake
