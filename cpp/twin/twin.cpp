#include "twin.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <deque>
#include <fstream>
#include <random>
#include <sstream>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include "../pico/test_support/fake_hal.hpp"
#include "config.hpp"
#include "core.hpp"
#include "face_mesh.hpp"
#include "monitor.hpp"
#include "pico_link.hpp"

namespace h2wake::twin {

namespace {
constexpr double kPi = 3.14159265358979323846;
double rad(double deg) { return deg * kPi / 180.0; }
double deg(double r) { return r * 180.0 / kPi; }

Frame orient(Vec3 pos, double yaw, double pitch) {
    double cp = std::cos(pitch), sp = std::sin(pitch);
    Vec3 r{1, 0, 0}, f{0, cp, -sp}, u{0, sp, cp};
    double c = std::cos(yaw), s = std::sin(yaw);
    auto y = [&](Vec3 v) { return Vec3{v.x * c + v.y * s, -v.x * s + v.y * c, v.z}; };
    return {pos, y(r), y(f), y(u)};
}

// 3x3 homography mapping src[i] -> dst[i] (4 points); OpenCV 5 moved
// getPerspectiveTransform out of imgproc, so it is solved here directly.
cv::Mat homography(const cv::Point2f src[4], const cv::Point2f dst[4]) {
    cv::Mat A(8, 8, CV_64F), b(8, 1, CV_64F);
    for (int i = 0; i < 4; ++i) {
        double x = src[i].x, y = src[i].y, u = dst[i].x, v = dst[i].y;
        double r0[8] = {x, y, 1, 0, 0, 0, -u * x, -u * y};
        double r1[8] = {0, 0, 0, x, y, 1, -v * x, -v * y};
        for (int j = 0; j < 8; ++j) {
            A.at<double>(2 * i, j) = r0[j];
            A.at<double>(2 * i + 1, j) = r1[j];
        }
        b.at<double>(2 * i) = u;
        b.at<double>(2 * i + 1) = v;
    }
    cv::Mat h;
    cv::solve(A, b, h, cv::DECOMP_LU);
    cv::Mat H(3, 3, CV_64F);
    for (int j = 0; j < 8; ++j) H.at<double>(j / 3, j % 3) = h.at<double>(j);
    H.at<double>(2, 2) = 1;
    return H;
}

Frame look_at(Vec3 pos, Vec3 target) {
    Vec3 f = normalize(target - pos);
    Vec3 r = normalize(cross(f, {0, 0, 1}));
    return {pos, r, f, cross(r, f)};
}
}  // namespace

Vec3 cross(Vec3 a, Vec3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
double norm(Vec3 a) { return std::sqrt(dot(a, a)); }
Vec3 normalize(Vec3 a) {
    double n = norm(a);
    return n > 0 ? a * (1.0 / n) : a;
}

const char* eyes_name(Eyes e) {
    switch (e) {
        case Eyes::Open: return "open";
        case Eyes::Closed: return "closed";
        case Eyes::SquintLight: return "squint-light";
        case Eyes::SquintStrong: return "squint-strong";
    }
    return "?";
}

// ---- geometry ---------------------------------------------------------------
bool Geometry::load(const std::string& path, std::string* error) {
    std::ifstream in(path);
    if (!in) {
        *error = "cannot read " + path;
        return false;
    }
    std::string line;
    while (std::getline(in, line)) {
        auto eq = line.find('=');
        if (line.empty() || line[0] == '#' || line[0] == '[' || eq == std::string::npos) continue;
        std::string key = line.substr(0, eq);
        key.erase(key.find_last_not_of(" \t") + 1);
        double v = std::atof(line.c_str() + eq + 1);
        const std::pair<const char*, double*> keys[] = {
            {"pivot_above_yoke_base", &pivot_above_yoke_base}, {"frame_half_width", &frame_half_width},
            {"frame_half_depth", &frame_half_depth},           {"frame_half_height", &frame_half_height},
            {"yoke_half_width", &yoke_half_width},             {"box_width", &box_width},
            {"box_depth", &box_depth},                         {"box_height", &box_height},
            {"yoke_base_above_lid", &yoke_base_above_lid},     {"camera_above_frame_top", &camera_above_frame_top},
            {"camera_forward", &camera_forward},               {"camera_hfov_deg", &camera_hfov_deg},
            {"fan_radius", &fan_radius},
        };
        for (auto& [name, ptr] : keys)
            if (key == name) *ptr = v;
    }
    return true;
}

Frame Kinematics::yoke(double pan_deg) const {
    return orient({0, 0, g.pivot_height()}, rad(pan_sign * (pan_deg - 90)), 0);
}

Frame Kinematics::head(double pan_deg, double tilt_deg) const {
    return orient({0, 0, g.pivot_height()}, rad(pan_sign * (pan_deg - 90)), rad(tilt_sign * (tilt_deg - 90)));
}

Frame Kinematics::camera(double pan_deg, double tilt_deg) const {
    Frame h = head(pan_deg, tilt_deg);
    h.pos = h.to_world({0, g.camera_forward, g.frame_half_height + g.camera_above_frame_top});
    return h;
}

bool Mesh::load_obj(const std::string& path) {
    std::ifstream in(path);
    if (!in) return false;
    std::string line;
    while (std::getline(in, line)) {
        std::istringstream s(line);
        std::string tag;
        s >> tag;
        if (tag == "v") {
            Vec3 p;
            s >> p.x >> p.y >> p.z;
            v.push_back(p);
        } else if (tag == "f") {
            std::array<int, 3> t;
            s >> t[0] >> t[1] >> t[2];
            for (int& i : t) --i;
            f.push_back(t);
        }
    }
    return !v.empty() && !f.empty();
}

PinholeCamera PinholeCamera::from_hfov(int w, int h, double hfov_deg) {
    PinholeCamera k;
    k.width = w;
    k.height = h;
    k.fx = (w / 2.0) / std::tan(rad(hfov_deg) / 2);
    return k;
}

bool PinholeCamera::project(const Frame& cam, Vec3 p, cv::Point2d* px, double* depth) const {
    Vec3 d = p - cam.pos;
    double z = dot(d, cam.fwd);
    if (z < 10) return false;
    px->x = fx * dot(d, cam.right) / z + width / 2.0;
    px->y = -fx * dot(d, cam.up) / z + height / 2.0;
    if (depth) *depth = z;
    return true;
}

// ---- person -----------------------------------------------------------------
bool Person::load(const std::string& dir, std::string* error) {
    const char* files[4] = {"astronaut_640.png", "astronaut_closed.png", "astronaut_squint_light.png",
                            "astronaut_squint_strong.png"};
    cv::Mat full[4];
    for (int i = 0; i < 4; ++i) {
        full[i] = cv::imread(dir + "/" + files[i]);
        if (full[i].empty()) {
            *error = std::string("cannot read ") + files[i];
            return false;
        }
    }
    {
        // Face box from the open-eyes photo, then a head-and-shoulders crop.
        FaceMeshOptions o;
        o.model_dir = dir + "/../../models";
        FaceMesh mesh(o);
        FaceResult r = mesh.process(full[0]);
        if (!r.face) {
            *error = "no face in astronaut_640.png";
            return false;
        }
        float x0 = 1e9f, x1 = -1e9f, y0 = 1e9f, y1 = -1e9f;
        for (auto& p : r.landmarks) {
            x0 = std::min(x0, p.x), x1 = std::max(x1, p.x);
            y0 = std::min(y0, p.y), y1 = std::max(y1, p.y);
        }
        double W = full[0].cols, H = full[0].rows;
        double fw = (x1 - x0) * W, cx = (x0 + x1) / 2 * W, cy = (y0 + y1) / 2 * H;
        mm_per_px = 145.0 / fw;  // adult face (cheek to cheek) ~145 mm
        cv::Rect crop(int(cx - 1.5 * fw), int(cy - 1.2 * fw), int(3.0 * fw), int(3.4 * fw));
        crop &= cv::Rect(0, 0, int(W), int(H));
        for (int i = 0; i < 4; ++i) textures[i].image = full[i](crop).clone();
        face_px = {cx - crop.x, cy - crop.y};
    }
    return true;
}

// ---- world ------------------------------------------------------------------
World::World(const Person* person) : person_(person) {
    // A yellow wall (like the room in the photo) with a window frame, a door
    // and some texture, so the camera image is not flat.
    wall_ = cv::Mat(750, 1500, CV_8UC3, cv::Scalar(70, 200, 215));
    cv::RNG rng(7);
    cv::Mat noise(wall_.size(), CV_8UC3);
    rng.fill(noise, cv::RNG::NORMAL, 0, 7);
    wall_ += noise;
    cv::rectangle(wall_, {1050, 60}, {1450, 560}, {90, 90, 90}, 18);
    cv::rectangle(wall_, {1068, 78}, {1432, 542}, {205, 215, 205}, cv::FILLED);
    cv::line(wall_, {1250, 78}, {1250, 542}, {90, 90, 90}, 10);
    cv::rectangle(wall_, {120, 180}, {330, 750}, {40, 110, 170}, cv::FILLED);
    cv::rectangle(wall_, {0, 700}, {1500, 750}, {60, 60, 60}, cv::FILLED);
}

std::array<Vec3, 4> World::billboard(const Person& person, const PersonState& p, Vec3 look_from, const cv::Mat& tex) {
    Vec3 n = normalize(Vec3{look_from.x - p.face.x, look_from.y - p.face.y, 0});
    Vec3 ez{0, 0, 1};
    Vec3 ex = normalize(cross(ez, n));
    double s = person.mm_per_px;
    auto at = [&](double u, double v) {
        return p.face + ex * ((u - person.face_px.x) * s) - ez * ((v - person.face_px.y) * s);
    };
    double W = tex.cols, H = tex.rows;
    return {at(0, 0), at(W, 0), at(W, H), at(0, H)};
}

void World::draw_quad(const cv::Mat& tex, const std::array<Vec3, 4>& c, const Frame& cam, const PinholeCamera& k,
                      cv::Mat* out) {
    cv::Point2f dst[4];
    for (int i = 0; i < 4; ++i) {
        cv::Point2d p;
        if (!k.project(cam, c[i], &p)) return;  // (partly) behind the camera: skip
        dst[i] = cv::Point2f(float(p.x), float(p.y));
    }
    cv::Point2f src[4] = {{0, 0}, {float(tex.cols), 0}, {float(tex.cols), float(tex.rows)}, {0, float(tex.rows)}};
    cv::Mat H = homography(src, dst);
    cv::warpPerspective(tex, *out, H, out->size(), cv::INTER_LINEAR, cv::BORDER_TRANSPARENT);
}

void World::render(const Frame& cam, const PinholeCamera& k, const PersonState& p, cv::Mat* out) const {
    out->create(k.height, k.width, CV_8UC3);
    out->setTo(cv::Scalar(55, 55, 55));
    draw_quad(wall_, {Vec3{-3000, 2200, 2250}, Vec3{3000, 2200, 2250}, Vec3{3000, 2200, -750}, Vec3{-3000, 2200, -750}},
              cam, k, out);
    if (p.present) {
        const cv::Mat& tex = person_->textures[int(p.eyes)].image;
        draw_quad(tex, billboard(*person_, p, cam.pos, tex), cam, k, out);
    }
}

// ---- demo timeline ----------------------------------------------------------
PersonState demo_script(double t) {
    PersonState p;
    p.face = {0, 600, 420};
    auto between = [&](double a, double b) { return t >= a && t < b; };
    if (t < 6) {
        p.note = "seated";
    } else if (between(6, 18)) {
        p.face.x = 150 * std::sin(2 * kPi * (t - 6) / 6);
        p.face.z += 20 * std::sin(2 * kPi * (t - 6) / 3);
        p.note = "sway";
    } else if (between(18, 22)) {
        p.face.y = 600 - 180 * std::sin(kPi * (t - 18) / 4);
        p.note = "lean in";
    } else if (between(24, 27) || between(29, 33) || between(37, 41)) {
        p.eyes = Eyes::Closed;
        p.note = "eyes closed";
    } else if (between(33, 37)) {
        p.eyes = Eyes::SquintLight;
        p.note = "squint (light)";
    } else if (between(41, 45)) {
        p.eyes = Eyes::SquintStrong;
        p.note = "squint (strong)";
    } else if (between(48, 50)) {
        p.face.x = 600 * (t - 48);
        p.note = "walks away";
    } else if (between(50, 58)) {
        p.present = false;
        p.note = "away";
    } else if (t >= 58) {
        p.face = {-100, 650, 400};
        p.note = "returns";
    } else {
        p.note = "awake";
    }
    return p;
}

// ---- external 3D view ---------------------------------------------------------
ExternalView::ExternalView(const Kinematics& kin, const Mesh& yoke, const Mesh& frame, const Person& person)
    : kin_(kin), yoke_(yoke), frame_(frame), person_(person) {
    cam_ = look_at({1250, -350, 700}, {0, 330, 230});
    k_ = PinholeCamera::from_hfov(640, 480, 55);
}

void ExternalView::render(const Sample& s, cv::Mat* out) const {
    out->create(480, 640, CV_8UC3);
    out->setTo(cv::Scalar(238, 238, 238));
    auto line3 = [&](Vec3 a, Vec3 b, cv::Scalar c, int w) {
        cv::Point2d pa, pb;
        if (k_.project(cam_, a, &pa) && k_.project(cam_, b, &pb)) cv::line(*out, pa, pb, c, w, cv::LINE_AA);
    };
    for (int x = -600; x <= 1200; x += 100) line3({double(x), -400, 0}, {double(x), 1200, 0}, {215, 215, 215}, 1);
    for (int y = -400; y <= 1200; y += 100) line3({-600, double(y), 0}, {1200, double(y), 0}, {215, 215, 215}, 1);

    if (s.person.present) {
        const cv::Mat& tex = person_.textures[int(s.person.eyes)].image;
        Frame dev = kin_.camera(s.pan, s.tilt);
        World::draw_quad(tex, World::billboard(person_, s.person, dev.pos, tex), cam_, k_, out);
    }

    struct Tri {
        cv::Point pts[3];
        double depth;
        cv::Scalar color;
    };
    std::vector<Tri> tris;
    const Vec3 light = normalize({0.45, -0.5, 0.75});
    auto add = [&](Vec3 a, Vec3 b, Vec3 c, cv::Scalar base) {
        cv::Point2d pa, pb, pc;
        double da, db, dc;
        if (!k_.project(cam_, a, &pa, &da) || !k_.project(cam_, b, &pb, &db) || !k_.project(cam_, c, &pc, &dc)) return;
        Vec3 n = normalize(cross(b - a, c - a));
        double shade = 0.45 + 0.55 * std::fabs(dot(n, light));
        tris.push_back({{pa, pb, pc}, (da + db + dc) / 3, base * shade});
    };
    auto add_mesh = [&](const Mesh& m, const Frame& fr, cv::Scalar color) {
        for (auto& t : m.f) add(fr.to_world(m.v[t[0]]), fr.to_world(m.v[t[1]]), fr.to_world(m.v[t[2]]), color);
    };
    auto add_box = [&](const Frame& fr, Vec3 lo, Vec3 hi, cv::Scalar color) {
        Vec3 c[8];
        for (int i = 0; i < 8; ++i)
            c[i] = fr.to_world({i & 1 ? hi.x : lo.x, i & 2 ? hi.y : lo.y, i & 4 ? hi.z : lo.z});
        const int q[6][4] = {{0, 1, 3, 2}, {4, 5, 7, 6}, {0, 1, 5, 4}, {2, 3, 7, 6}, {0, 2, 6, 4}, {1, 3, 7, 5}};
        for (auto& f : q) {
            add(c[f[0]], c[f[1]], c[f[2]], color);
            add(c[f[0]], c[f[2]], c[f[3]], color);
        }
    };
    const Geometry& g = kin_.g;
    const Frame world{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    add_box(world, {-g.box_width / 2, -g.box_depth / 2, 0}, {g.box_width / 2, g.box_depth / 2, g.box_height},
            {205, 175, 250});
    add_mesh(yoke_, kin_.yoke(s.pan), {200, 160, 250});
    Frame head = kin_.head(s.pan, s.tilt);
    add_mesh(frame_, head, {215, 185, 255});
    const int seg = 28;  // fan blades as a dark disc
    for (int i = 0; i < seg; ++i) {
        double a0 = 2 * kPi * i / seg, a1 = 2 * kPi * (i + 1) / seg;
        add(head.to_world({0, 0, 0}), head.to_world({66 * std::cos(a0), 0, 66 * std::sin(a0)}),
            head.to_world({66 * std::cos(a1), 0, 66 * std::sin(a1)}), s.fan ? cv::Scalar(90, 70, 40) : cv::Scalar(40, 40, 40));
    }
    Frame camf = kin_.camera(s.pan, s.tilt);
    Frame cam_local = camf;
    cam_local.pos = camf.pos - camf.fwd * 15;
    add_box(cam_local, {-28, -15, -22}, {28, 15, 22}, {30, 30, 30});

    std::sort(tris.begin(), tris.end(), [](const Tri& a, const Tri& b) { return a.depth > b.depth; });
    for (auto& t : tris) cv::fillConvexPoly(*out, t.pts, 3, t.color, cv::LINE_AA);

    // Fan axis (airflow) and camera axis.
    line3(head.pos, head.pos + head.fwd * 900, s.fan ? cv::Scalar(255, 160, 0) : cv::Scalar(170, 170, 170), s.fan ? 3 : 1);
    line3(camf.pos, camf.pos + camf.fwd * 900, {0, 160, 0}, 1);
    if (s.person.present) {
        cv::Point2d f;
        if (k_.project(cam_, s.person.face, &f)) cv::circle(*out, f, 5, {0, 0, 255}, 2, cv::LINE_AA);
    }
    char buf[128];
    std::snprintf(buf, sizeof buf, "pan %.1f  tilt %.1f   fan %s   aim err %.1f deg", s.pan, s.tilt,
                  s.fan ? "ON" : "off", s.aim_error_deg);
    cv::putText(*out, buf, {10, 24}, cv::FONT_HERSHEY_SIMPLEX, 0.55, {40, 40, 40}, 1, cv::LINE_AA);
    std::snprintf(buf, sizeof buf, "person: %s, eyes %s", s.person.note.c_str(), eyes_name(s.person.eyes));
    cv::putText(*out, buf, {10, 48}, cv::FONT_HERSHEY_SIMPLEX, 0.55, {40, 40, 40}, 1, cv::LINE_AA);
    cv::putText(*out, "blue/orange: fan axis   green: camera axis   red: face", {10, 470}, cv::FONT_HERSHEY_SIMPLEX,
                0.45, {80, 80, 80}, 1, cv::LINE_AA);
}

// ---- simulation ---------------------------------------------------------------
namespace {
class Wire : public SerialPort {
public:
    explicit Wire(pico::testing::FakeHal* hal) : hal_(hal) {}
    long write(const char* d, size_t n) override {
        hal_->uart_rx.insert(hal_->uart_rx.end(), d, d + n);
        return long(n);
    }
    long read(char* buf, size_t cap) override {
        size_t n = std::min(cap, hal_->uart_tx.size());
        std::memcpy(buf, hal_->uart_tx.data(), n);
        hal_->uart_tx.erase(0, n);
        return long(n);
    }
    std::string last_error() const override { return ""; }

private:
    pico::testing::FakeHal* hal_;
};

struct LinkOut : PicoOut {
    PicoLink* link = nullptr;
    void send_state(char c, bool f, double x, double y, uint32_t n, bool force) override {
        link->send_state(c, f, x, y, n, force);
    }
    void poll() override { link->poll(); }
};

double pulse_to_deg(uint32_t us) { return (double(us) - 1000.0) / 1000.0 * 180.0; }
}  // namespace

struct Simulation::Impl {
    Options opt;
    Kinematics kin;
    Mesh yoke, frame;
    Person person;
    std::unique_ptr<World> world;
    PinholeCamera k;
    std::unique_ptr<FaceMesh> mesh;
    pico::testing::FakeHal hal;
    std::unique_ptr<pico::Firmware> fw;
    std::unique_ptr<PicoLink> link;
    LinkOut out;
    Settings settings;
    std::unique_ptr<Monitor> monitor;
    size_t servo_seen = 0;
    bool attached[2] = {false, false};
    double cmd[2] = {90, 90}, phys[2] = {75, 100};  // where the head was left
};

Simulation::Simulation(Options opt) : impl_(std::make_unique<Impl>()) { impl_->opt = std::move(opt); }
Simulation::~Simulation() = default;

bool Simulation::run(std::vector<Sample>* samples) {
    Impl& m = *impl_;
    const Options& o = m.opt;
    const std::string twin_dir = o.source_dir + "/twin/assets";
    if (!m.kin.g.load(twin_dir + "/geometry.ini", &error_)) return false;
    m.kin.pan_sign = o.pan_sign;
    m.kin.tilt_sign = o.tilt_sign;
    if (!m.yoke.load_obj(twin_dir + "/yoke.obj") || !m.frame.load_obj(twin_dir + "/frame.obj")) {
        error_ = "cannot read twin meshes in " + twin_dir;
        return false;
    }
    if (!m.person.load(o.source_dir + "/tests/data", &error_)) return false;
    m.world = std::make_unique<World>(&m.person);
    m.k = PinholeCamera::from_hfov(640, 480, m.kin.g.camera_hfov_deg);
    FaceMeshOptions fo;
    fo.model_dir = o.source_dir + "/models";
    m.mesh = std::make_unique<FaceMesh>(fo);

    m.fw = std::make_unique<pico::Firmware>(m.hal);
    m.link = std::make_unique<PicoLink>(
        "/dev/serial0",
        [&m](const std::string&, std::string*) -> std::unique_ptr<SerialPort> { return std::make_unique<Wire>(&m.hal); },
        [&m] { return m.hal.now_ms() / 1000.0; });
    m.out.link = m.link.get();
    m.settings.fan_aim_offset = o.fan_aim_offset;
    m.monitor = std::make_unique<Monitor>(m.settings, &m.out);

    const uint32_t t0_ms = m.hal.now_ms();
    m.fw->start();  // boot delay; the servos attach at center one after the other
    if (o.pan_direction < 0) {
        m.hal.usb_type("cal\nset pan direction -1\nend\n");
        pico::testing::run_loop(*m.fw, m.hal, 50);
    }

    cv::VideoWriter video;
    if (!o.video_path.empty()) {
        video.open(o.video_path, cv::VideoWriter::fourcc('m', 'p', '4', 'v'), o.fps, {1280, 540});
        if (!video.isOpened()) {
            error_ = "cannot write " + o.video_path;
            return false;
        }
    }
    ExternalView ext(m.kin, m.yoke, m.frame, m.person);
    std::mt19937 rng(42);
    std::normal_distribution<double> gauss(0, 1);
    struct Pending {
        InferenceOutput out;
    };
    std::deque<Pending> queue;
    auto script = o.script ? o.script : demo_script;
    const uint32_t step_ms = uint32_t(std::lround(1000 / o.fps));
    View view;
    double prev_t = (m.hal.now_ms() - t0_ms) / 1000.0;
    bool fan_on = false;
    cv::Mat raw, noise(480, 640, CV_16SC3, cv::Scalar::all(0));
    int key_index = 0;
    const double keyframes[] = {3, 12, 26.5, 35, 43, 53, 61};

    for (;;) {
        double t = (m.hal.now_ms() - t0_ms) / 1000.0;
        if (t > o.duration) break;
        double dt = t - prev_t;
        prev_t = t;

        // Servo pulses from the firmware -> commanded angle; physical angle slews.
        for (; m.servo_seen < m.hal.servo.size(); ++m.servo_seen) {
            const auto& e = m.hal.servo[m.servo_seen];
            int i = e.gpio == 14 ? 0 : e.gpio == 15 ? 1 : -1;
            if (i < 0) continue;
            if (e.kind == pico::testing::ServoEvent::Detach) {
                m.attached[i] = false;
            } else {
                m.attached[i] = true;
                m.cmd[i] = pulse_to_deg(e.pulse_us);
            }
        }
        for (int i = 0; i < 2; ++i) {
            if (!m.attached[i]) continue;
            double step = o.servo_slew_dps * dt, d = m.cmd[i] - m.phys[i];
            m.phys[i] += std::clamp(d, -step, step);
        }

        PersonState ps = script(t);
        double jx = 0, jy = 0;
        if (fan_on) {
            jx = gauss(rng) * o.vibration_deg;
            jy = gauss(rng) * o.vibration_deg;
        }
        Frame cam = m.kin.camera(m.phys[0] + jx, m.phys[1] + jy);
        m.world->render(cam, m.k, ps, &raw);
        cv::randn(noise, cv::Scalar::all(0), cv::Scalar::all(3));  // sensor noise, all channels
        raw.convertTo(raw, CV_16SC3);
        raw += noise;
        raw.convertTo(raw, CV_8UC3);

        Pending p;
        cv::flip(raw, p.out.frame, 1);  // the app mirrors before inference
        auto t_inf = cv::getTickCount();
        p.out.result = m.mesh->process(p.out.frame);
        p.out.ms = (cv::getTickCount() - t_inf) * 1000.0 / cv::getTickFrequency();
        p.out.ok = true;
        queue.push_back(std::move(p));

        Sample s;
        s.t = t;
        s.person = ps;
        if (int(queue.size()) > o.latency_frames) {
            InferenceOutput res = std::move(queue.front().out);
            queue.pop_front();
            view = m.monitor->on_output(res, t);
            s.infer_ms = res.ms;
            if (video.isOpened()) {
                std::string footer = std::string("PICO ") + m.link->describe() + (fan_on ? " | FAN ON" : " | FAN off");
                draw(res.frame, view, o.fps, footer, m.settings.ear_threshold);
                Sample now = s;
                now.pan = m.phys[0];
                now.tilt = m.phys[1];
                now.fan = fan_on;
                if (ps.present)
                    now.aim_error_deg =
                        deg(std::acos(std::clamp(dot(normalize(ps.face - cam.pos), cam.fwd), -1.0, 1.0)));
                cv::Mat right;
                ext.render(now, &right);
                cv::Mat canvas(540, 1280, CV_8UC3, cv::Scalar(30, 30, 30));
                res.frame.copyTo(canvas(cv::Rect(0, 0, 640, 480)));
                right.copyTo(canvas(cv::Rect(640, 0, 640, 480)));
                char bar[200];
                std::snprintf(bar, sizeof bar,
                              "t=%5.1fs  %-15s EAR %.3f / %.3f  drowsy count %d   (left: Pi app view, right: twin)", t,
                              status_name(view.status), view.left_ear, view.right_ear, m.monitor->drowsy_events());
                cv::putText(canvas, bar, {12, 515}, cv::FONT_HERSHEY_SIMPLEX, 0.6, {235, 235, 235}, 1, cv::LINE_AA);
                video.write(canvas);
                if (!o.keyframes_dir.empty() && key_index < int(std::size(keyframes)) && t >= keyframes[key_index]) {
                    char name[64];
                    std::snprintf(name, sizeof name, "/twin_t%04.1f.png", t);
                    cv::imwrite(o.keyframes_dir + name, canvas);
                    ++key_index;
                }
            }
        }
        s.detected = view.face;
        s.status = status_name(view.status);
        s.ear_l = view.left_ear;
        s.ear_r = view.right_ear;
        s.count = m.monitor->drowsy_events();

        pico::testing::run_loop(*m.fw, m.hal, step_ms);
        fan_on = m.hal.fan_pin == pico::kFanActiveLevel;

        s.pan_cmd = m.cmd[0];
        s.tilt_cmd = m.cmd[1];
        s.pan = m.phys[0];
        s.tilt = m.phys[1];
        s.fan = fan_on;
        Frame cam_now = m.kin.camera(m.phys[0], m.phys[1]);
        Frame head = m.kin.head(m.phys[0], m.phys[1]);
        if (ps.present) {
            Vec3 to_face = ps.face - cam_now.pos;
            s.aim_error_deg = deg(std::acos(std::clamp(dot(normalize(to_face), cam_now.fwd), -1.0, 1.0)));
            Vec3 d = ps.face - head.pos;
            s.fan_miss_mm = norm(d - head.fwd * dot(d, head.fwd));
        }
        samples->push_back(s);
    }
    return true;
}

}  // namespace h2wake::twin
