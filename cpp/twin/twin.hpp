// H2WAKE digital twin.
//
// The physical build (hardware/H2wake_rev2.0.3mf + photo) as a simulation:
//   * kinematics: pan axis through the yoke centre, tilt axis through the yoke
//     pivot holes (98.5 mm above the yoke base, measured from the 3MF), USB
//     webcam on top of the fan frame -- camera and fan move together
//   * servos: driven by the real Pico firmware core (fake RP2040), physical
//     angle follows the PWM pulse with a slew limit
//   * camera: pinhole render of a room and a person (a photo billboard with
//     open / closed / squinting eyes) from the camera pose; fan vibration
//     shakes the camera while the fan runs
//   * Pi app: the real FaceMesh (ONNX) + Monitor + PicoLink, bytes over a
//     virtual UART into the Pico core, with an inference latency
// Units: mm, degrees, seconds.  World: table top z = 0, pan axis on x = y = 0,
// +y towards the user, z up.
#pragma once

#include <array>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace h2wake::twin {

struct Vec3 {
    double x = 0, y = 0, z = 0;
};
inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(Vec3 a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline double dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 cross(Vec3 a, Vec3 b);
double norm(Vec3 a);
Vec3 normalize(Vec3 a);

struct Geometry {
    // [measured] from the 3MF
    double pivot_above_yoke_base = 98.5, frame_half_width = 73, frame_half_depth = 20, frame_half_height = 70;
    double yoke_half_width = 95, box_width = 210, box_depth = 152.8;
    // [assumed] from the photo
    double box_height = 85, yoke_base_above_lid = 8, camera_above_frame_top = 45, camera_forward = 10;
    double camera_hfov_deg = 60, fan_radius = 60;

    bool load(const std::string& ini_path, std::string* error);
    double pivot_height() const { return box_height + yoke_base_above_lid + pivot_above_yoke_base; }
};

// Orientation of the head for servo angles (90 = straight ahead).
// pan_sign / tilt_sign: how the servo is mounted.  +1: a larger pan angle
// turns the camera to its right, a larger tilt angle pitches it down -- the
// way the firmware's default direction (+1) expects.
struct Frame {
    Vec3 pos, right, fwd, up;
    Vec3 to_world(Vec3 local) const { return pos + right * local.x + fwd * local.y + up * local.z; }
};

struct Kinematics {
    Geometry g;
    int pan_sign = 1, tilt_sign = 1;
    Frame yoke(double pan_deg) const;                     // turns with pan only
    Frame head(double pan_deg, double tilt_deg) const;    // fan frame, origin on the tilt axis
    Frame camera(double pan_deg, double tilt_deg) const;  // webcam optical centre
};

struct Mesh {
    std::vector<Vec3> v;
    std::vector<std::array<int, 3>> f;
    bool load_obj(const std::string& path);
};

struct PinholeCamera {
    int width = 640, height = 480;
    double fx = 554;  // from the horizontal field of view
    static PinholeCamera from_hfov(int w, int h, double hfov_deg);
    // false when the point is behind the camera
    bool project(const Frame& cam, Vec3 world, cv::Point2d* px, double* depth = nullptr) const;
};

enum class Eyes { Open, Closed, SquintLight, SquintStrong };
const char* eyes_name(Eyes e);

// A person as a textured photo billboard that faces the device.
struct Person {
    struct Texture {
        cv::Mat image;  // cropped photo (head and shoulders)
    };
    std::array<Texture, 4> textures;  // indexed by Eyes
    cv::Point2d face_px;              // face centre in the crop
    double mm_per_px = 1;
    bool load(const std::string& data_dir, std::string* error);  // uses FaceMesh to find the face
};

struct PersonState {
    bool present = true;
    Vec3 face{0, 600, 420};  // face centre
    Eyes eyes = Eyes::Open;
    std::string note;
};

// Renders the camera view of the room and the person.
class World {
public:
    explicit World(const Person* person);
    void render(const Frame& cam, const PinholeCamera& k, const PersonState& p, cv::Mat* out) const;
    // Draws a textured quad (corners in texture order TL, TR, BR, BL) into out.
    static void draw_quad(const cv::Mat& tex, const std::array<Vec3, 4>& corners, const Frame& cam,
                          const PinholeCamera& k, cv::Mat* out);
    static std::array<Vec3, 4> billboard(const Person& person, const PersonState& p, Vec3 look_from,
                                         const cv::Mat& tex);

private:
    const Person* person_;
    cv::Mat wall_;
};

// Per-frame record of the simulation.
struct Sample {
    double t = 0;
    PersonState person;
    double pan_cmd = 90, tilt_cmd = 90, pan = 90, tilt = 90;  // servo command vs physical
    bool detected = false;
    std::string status;
    double ear_l = NAN, ear_r = NAN;
    bool fan = false;
    int count = 0;
    double aim_error_deg = NAN;  // camera axis vs direction to the face
    double fan_miss_mm = NAN;    // distance between the face and the fan axis
    double infer_ms = 0;
};

struct Options {
    std::string source_dir;          // cpp/
    double duration = 62;            // seconds after boot
    double fps = 30;
    int latency_frames = 2;          // camera -> result delay on the Pi
    double servo_slew_dps = 300;     // loaded servo speed
    double vibration_deg = 0.35;     // camera shake (1 sigma) while the fan runs
    int pan_sign = 1, tilt_sign = 1; // servo mounting (see Kinematics)
    int pan_direction = 1;           // firmware calibration 'direction'
    double fan_aim_offset = 0;       // Pi setting (see config.hpp)
    std::function<PersonState(double)> script;  // person over time; default: demo_script
    std::string video_path;          // optional mp4 (camera view + 3D view)
    std::string keyframes_dir;       // optional PNG snapshots
};

PersonState demo_script(double t);

class Simulation {
public:
    explicit Simulation(Options opt);
    ~Simulation();
    // Runs the whole timeline; returns false on setup errors (see error()).
    bool run(std::vector<Sample>* samples);
    const std::string& error() const { return error_; }

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    std::string error_;
};

// Renders the outside view of the device and the person (painter's algorithm).
class ExternalView {
public:
    ExternalView(const Kinematics& kin, const Mesh& yoke, const Mesh& frame, const Person& person);
    void render(const Sample& s, cv::Mat* out) const;

private:
    const Kinematics& kin_;
    const Mesh& yoke_;
    const Mesh& frame_;
    const Person& person_;
    Frame cam_;
    PinholeCamera k_;
};

}  // namespace h2wake::twin
