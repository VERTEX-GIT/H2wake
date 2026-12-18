#include "device_view.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>

#include <opencv2/imgproc.hpp>

namespace h2wake {

namespace {

using V3 = DeviceView::V3;

constexpr double kPi = 3.14159265358979323846;

V3 add(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
V3 sub(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
V3 mul(V3 a, double s) { return {a.x * s, a.y * s, a.z * s}; }
double dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
V3 cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
V3 unit(V3 a) {
    double n = std::sqrt(dot(a, a));
    return n > 0 ? mul(a, 1 / n) : a;
}

// Same kinematics as twin.cpp (orient / Kinematics::head).
struct Pose3 {
    V3 pos, r, f, u;
    V3 world(V3 p) const { return add(pos, add(mul(r, p.x), add(mul(f, p.y), mul(u, p.z)))); }
};

Pose3 orient(V3 pos, double yaw, double pitch) {
    double cp = std::cos(pitch), sp = std::sin(pitch), c = std::cos(yaw), s = std::sin(yaw);
    auto y = [&](V3 v) { return V3{v.x * c + v.y * s, -v.x * s + v.y * c, v.z}; };
    return {pos, y({1, 0, 0}), y({0, cp, -sp}), y({0, sp, cp})};
}

bool load_obj(const std::string& path, std::vector<V3>* v, std::vector<std::array<int, 3>>* f) {
    std::ifstream in(path);
    if (!in) return false;
    std::string line;
    while (std::getline(in, line)) {
        std::istringstream s(line);
        std::string tag;
        s >> tag;
        if (tag == "v") {
            V3 p;
            s >> p.x >> p.y >> p.z;
            v->push_back(p);
        } else if (tag == "f") {
            std::array<int, 3> t{};
            for (int& i : t) {
                std::string w;
                s >> w;
                i = std::atoi(w.c_str()) - 1;  // "i", "i/j" or "i/j/k"
            }
            f->push_back(t);
        }
    }
    return !v->empty() && !f->empty();
}

void add_box(std::vector<V3>* v, std::vector<std::array<int, 3>>* f, V3 c, V3 half) {
    int b = static_cast<int>(v->size());
    for (int i = 0; i < 8; ++i)
        v->push_back({c.x + (i & 1 ? half.x : -half.x), c.y + (i & 2 ? half.y : -half.y),
                      c.z + (i & 4 ? half.z : -half.z)});
    const int q[6][4] = {{0, 1, 3, 2}, {4, 6, 7, 5}, {0, 4, 5, 1}, {2, 3, 7, 6}, {0, 2, 6, 4}, {1, 5, 7, 3}};
    for (auto& k : q) {
        f->push_back({b + k[0], b + k[1], b + k[2]});
        f->push_back({b + k[0], b + k[2], b + k[3]});
    }
}

struct ViewCam {
    V3 eye, r, u, f;
    double focal, cx, cy;
    bool project(V3 p, cv::Point2d* px, double* depth) const {
        V3 d = sub(p, eye);
        double z = dot(d, f);
        if (z < 1) return false;
        *px = {cx + focal * dot(d, r) / z, cy - focal * dot(d, u) / z};
        *depth = z;
        return true;
    }
};

ViewCam make_view(int w, int h) {
    // Front-right three-quarter view, a little above the head.
    V3 target{0, 0, 170};
    double yaw = 35 * kPi / 180, dist = 1050;
    V3 eye{target.x + dist * std::sin(yaw), target.y + dist * std::cos(yaw), target.z + 330};
    ViewCam c;
    c.eye = eye;
    c.f = unit(sub(target, eye));
    c.r = unit(cross(c.f, {0, 0, 1}));
    c.u = cross(c.r, c.f);
    c.focal = 0.5 * h / std::tan(17.0 * kPi / 180);
    c.cx = w / 2.0;
    c.cy = h / 2.0 + 0.04 * h;
    return c;
}

cv::Point fixed(cv::Point2d p) { return {static_cast<int>(std::lround(p.x * 16)), static_cast<int>(std::lround(p.y * 16))}; }

}  // namespace

bool DeviceView::load(const std::string& dir, std::string* error) {
    loaded_ = false;
    double box_w = 210, box_d = 152.8, box_h = 85, lid = 8, pivot = 98.5, half_h = 70, cam_top = 45;
    {
        std::ifstream in(dir + "/geometry.ini");
        if (!in) {
            *error = "cannot read " + dir + "/geometry.ini";
            return false;
        }
        std::string line;
        while (std::getline(in, line)) {
            auto eq = line.find('=');
            if (line.empty() || line[0] == '#' || eq == std::string::npos) continue;
            std::string key = line.substr(0, eq);
            key.erase(key.find_last_not_of(" \t") + 1);
            double v = std::atof(line.c_str() + eq + 1);
            if (key == "box_width") box_w = v;
            else if (key == "box_depth") box_d = v;
            else if (key == "box_height") box_h = v;
            else if (key == "yoke_base_above_lid") lid = v;
            else if (key == "pivot_above_yoke_base") pivot = v;
            else if (key == "frame_half_height") half_h = v;
            else if (key == "camera_above_frame_top") cam_top = v;
            else if (key == "camera_forward") cam_fwd_ = v;
        }
    }
    pivot_height_ = box_h + lid + pivot;
    cam_up_ = half_h + cam_top;

    for (auto [name, part] : {std::pair{"yoke.obj", &yoke_}, std::pair{"frame.obj", &frame_}}) {
        part->v.clear();
        part->f.clear();
        if (!load_obj(dir + "/" + name, &part->v, &part->f)) {
            *error = "cannot read " + dir + "/" + name;
            return false;
        }
    }
    // Colours (BGR) as in the web viewer: pink box and yoke, magenta frame.
    yoke_.color = {214, 186, 245};
    frame_.color = {205, 105, 220};
    box_ = {};
    add_box(&box_.v, &box_.f, {0, 0, box_h / 2}, {box_w / 2, box_d / 2, box_h / 2});
    box_.color = {214, 186, 245};
    webcam_ = {};
    add_box(&webcam_.v, &webcam_.f, {0, cam_fwd_ - 15, cam_up_}, {28, 15, 22});
    webcam_.color = {32, 29, 29};
    fan_ = {};
    const int n = 36;
    const double r = 66;
    fan_.v.push_back({0, 1, 0});
    for (int i = 0; i < n; ++i) {
        double a = 2 * kPi * i / n;
        fan_.v.push_back({r * std::cos(a), 1, r * std::sin(a)});
    }
    for (int i = 0; i < n; ++i) fan_.f.push_back({0, 1 + i, 1 + (i + 1) % n});
    fan_.color = {48, 40, 38};
    loaded_ = true;
    has_last_ = false;
    return true;
}

void DeviceView::render(const DevicePose& pose, int width, int height, cv::Mat* out) {
    bool same = has_last_ && cache_.cols == width && cache_.rows == height && pose.valid == last_.valid &&
                std::fabs(pose.pan - last_.pan) < 0.05 && std::fabs(pose.tilt - last_.tilt) < 0.05 &&
                pose.pan_dir == last_.pan_dir && pose.tilt_dir == last_.tilt_dir && pose.fan == last_.fan &&
                pose.state == last_.state && pose.test_running == last_.test_running &&
                std::fabs(pose.test_progress - last_.test_progress) < 0.01 && pose.test_ready == last_.test_ready;
    if (!same) {
        cache_.create(height, width, CV_8UC3);
        draw(pose, cache_);
        last_ = pose;
        has_last_ = true;
    }
    cache_.copyTo(*out);
}

void DeviceView::draw(const DevicePose& pose, cv::Mat& img) const {
    img.setTo(cv::Scalar(242, 238, 236));
    if (!loaded_) return;
    const ViewCam cam = make_view(img.cols, img.rows);

    // Floor grid on the table top.
    for (int i = -4; i <= 4; ++i) {
        cv::Point2d a, b;
        double da, db;
        const cv::Scalar grid(215, 210, 208);
        if (cam.project({i * 100.0, -400, 0}, &a, &da) && cam.project({i * 100.0, 400, 0}, &b, &db))
            cv::line(img, fixed(a), fixed(b), grid, 1, cv::LINE_AA, 4);
        if (cam.project({-400, i * 100.0, 0}, &a, &da) && cam.project({400, i * 100.0, 0}, &b, &db))
            cv::line(img, fixed(a), fixed(b), grid, 1, cv::LINE_AA, 4);
    }

    const double rad = kPi / 180;
    const Pose3 world{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const Pose3 yoke = orient({0, 0, pivot_height_}, rad * pose.pan_dir * (pose.pan - 90), 0);
    const Pose3 head =
        orient({0, 0, pivot_height_}, rad * pose.pan_dir * (pose.pan - 90), rad * pose.tilt_dir * (pose.tilt - 90));

    struct Tri {
        cv::Point p[3];
        double depth;
        cv::Scalar color;
    };
    std::vector<Tri> tris;
    tris.reserve(yoke_.f.size() + frame_.f.size() + 64);
    const V3 light = unit({0.45, 0.55, 0.75});
    auto emit = [&](const Part& part, const Pose3& at, cv::Scalar tint) {
        std::vector<V3> w(part.v.size());
        std::vector<cv::Point2d> px(part.v.size());
        std::vector<double> dz(part.v.size());
        std::vector<char> ok(part.v.size());
        for (size_t i = 0; i < part.v.size(); ++i) {
            w[i] = at.world(part.v[i]);
            ok[i] = cam.project(w[i], &px[i], &dz[i]);
        }
        for (const auto& t : part.f) {
            if (!ok[t[0]] || !ok[t[1]] || !ok[t[2]]) continue;
            V3 n = unit(cross(sub(w[t[1]], w[t[0]]), sub(w[t[2]], w[t[0]])));
            double shade = 0.45 + 0.55 * std::fabs(dot(n, light));  // two-sided: OBJ winding varies
            cv::Scalar c(tint[0] * shade, tint[1] * shade, tint[2] * shade);
            tris.push_back({{fixed(px[t[0]]), fixed(px[t[1]]), fixed(px[t[2]])},
                            (dz[t[0]] + dz[t[1]] + dz[t[2]]) / 3, c});
        }
    };
    auto dim = [&](cv::Scalar c) { return pose.valid ? c : cv::Scalar(c[0] * .55 + 90, c[1] * .55 + 90, c[2] * .55 + 90); };
    emit(box_, world, dim(box_.color));
    emit(yoke_, yoke, dim(yoke_.color));
    emit(frame_, head, dim(frame_.color));
    emit(fan_, head, pose.fan ? cv::Scalar(140, 110, 60) : dim(fan_.color));
    emit(webcam_, head, dim(webcam_.color));
    std::sort(tris.begin(), tris.end(), [](const Tri& a, const Tri& b) { return a.depth > b.depth; });
    for (const Tri& t : tris) cv::fillConvexPoly(img, t.p, 3, t.color, cv::LINE_8, 4);

    // Camera axis (green) and fan axis (grey; cyan while the fan runs).
    auto ray = [&](V3 from, V3 dir, double len, cv::Scalar color, int thick) {
        cv::Point2d a, b;
        double da, db;
        if (cam.project(from, &a, &da) && cam.project(add(from, mul(dir, len)), &b, &db))
            cv::line(img, fixed(a), fixed(b), color, thick, cv::LINE_AA, 4);
    };
    ray(head.world({0, cam_fwd_, cam_up_}), head.f, 650, cv::Scalar(60, 170, 40), 2);
    ray(head.world({0, 2, 0}), head.f, 650, pose.fan ? cv::Scalar(230, 190, 40) : cv::Scalar(150, 150, 150),
        pose.fan ? 3 : 1);

    // HUD.
    char line[96];
    const cv::Scalar ink(60, 50, 50);
    if (pose.valid) std::snprintf(line, sizeof line, "PAN %.1f  TILT %.1f", pose.pan, pose.tilt);
    else std::snprintf(line, sizeof line, "NO ANGLES FROM PICO");
    cv::putText(img, "DEVICE (Pico angles)", {12, 24}, cv::FONT_HERSHEY_SIMPLEX, 0.5, ink, 1, cv::LINE_AA);
    cv::putText(img, line, {12, 48}, cv::FONT_HERSHEY_SIMPLEX, 0.55, ink, 1, cv::LINE_AA);
    if (!pose.state.empty())
        cv::putText(img, pose.state, {12, 70}, cv::FONT_HERSHEY_SIMPLEX, 0.5, ink, 1, cv::LINE_AA);
    if (pose.fan)
        cv::putText(img, "FAN ON", {12, img.rows - 16}, cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(40, 40, 220), 2,
                    cv::LINE_AA);

    // TEST button (click or key T): diagonal full sweep, then centre.
    cv::Rect b = test_button(img.cols, img.rows);
    cv::Scalar fill = pose.test_running ? cv::Scalar(60, 60, 200)
                      : pose.test_ready ? cv::Scalar(150, 95, 40)
                                        : cv::Scalar(170, 170, 170);
    cv::rectangle(img, b, fill, cv::FILLED, cv::LINE_AA);
    if (pose.test_running) {
        cv::Rect bar(b.x, b.y + b.height - 5, static_cast<int>(b.width * pose.test_progress), 5);
        cv::rectangle(img, bar, cv::Scalar(255, 255, 255), cv::FILLED);
    }
    const char* label = pose.test_running ? "STOP" : "TEST";
    int base = 0;
    cv::Size ts = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.7, 2, &base);
    cv::putText(img, label, {b.x + (b.width - ts.width) / 2, b.y + (b.height + ts.height) / 2 - 2},
                cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 255, 255), 2, cv::LINE_AA);
}

}  // namespace h2wake
