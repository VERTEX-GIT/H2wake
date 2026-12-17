// h2wake_twin: runs the digital-twin scenario and prints a test report.
//
//   h2wake_twin [--video out.mp4] [--keyframes DIR] [--csv out.csv]
//               [--latency N] [--slew DPS] [--vibration DEG]
//               [--pan-sign -1] [--pan-direction -1] [--duration S]
//               [--fan-aim-offset MM]
//
// Exit code 0 when every check passes, 1 otherwise.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>

#include "twin.hpp"

using namespace h2wake::twin;

namespace {

struct Check {
    std::string name, value, limit;
    bool pass;
};

// Stats over samples with a <= t < b.
template <typename F>
std::vector<double> collect(const std::vector<Sample>& s, double a, double b, F f) {
    std::vector<double> out;
    for (auto& x : s)
        if (x.t >= a && x.t < b) {
            double v = f(x);
            if (std::isfinite(v)) out.push_back(v);
        }
    return out;
}
double mean(const std::vector<double>& v) {
    double s = 0;
    for (double x : v) s += x;
    return v.empty() ? NAN : s / v.size();
}
double maxv(const std::vector<double>& v) {
    double m = -INFINITY;
    for (double x : v) m = std::max(m, x);
    return v.empty() ? NAN : m;
}
double rms(const std::vector<double>& v) {
    double s = 0;
    for (double x : v) s += x * x;
    return v.empty() ? NAN : std::sqrt(s / v.size());
}
// First time >= a where pred holds.
template <typename F>
double first(const std::vector<Sample>& s, double a, F pred) {
    for (auto& x : s)
        if (x.t >= a && pred(x)) return x.t;
    return NAN;
}
std::string fmt(const char* f, double v) {
    char b[64];
    std::snprintf(b, sizeof b, f, v);
    return b;
}

}  // namespace

int main(int argc, char** argv) {
    Options o;
    o.source_dir = H2WAKE_SOURCE_DIR;
    std::string csv, export_dir;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto next = [&] { return i + 1 < argc ? std::string(argv[++i]) : std::string(); };
        if (a == "--video") o.video_path = next();
        else if (a == "--keyframes") o.keyframes_dir = next();
        else if (a == "--csv") csv = next();
        else if (a == "--export-web") export_dir = next();
        else if (a == "--latency") o.latency_frames = std::atoi(next().c_str());
        else if (a == "--slew") o.servo_slew_dps = std::atof(next().c_str());
        else if (a == "--vibration") o.vibration_deg = std::atof(next().c_str());
        else if (a == "--pan-sign") o.pan_sign = std::atoi(next().c_str());
        else if (a == "--pan-direction") o.pan_direction = std::atoi(next().c_str());
        else if (a == "--fan-aim-offset") o.fan_aim_offset = std::atof(next().c_str());
        else if (a == "--duration") o.duration = std::atof(next().c_str());
        else {
            std::fprintf(stderr, "unknown option %s\n", a.c_str());
            return 2;
        }
    }
    if (!export_dir.empty()) {  // assets for the web viewer (docs/twin/web)
        Geometry g;
        Person person;
        std::string err;
        if (!g.load(o.source_dir + "/twin/assets/geometry.ini", &err) ||
            !person.load(o.source_dir + "/tests/data", &err)) {
            std::fprintf(stderr, "twin: %s\n", err.c_str());
            return 2;
        }
        const char* names[4] = {"open", "closed", "squint_light", "squint_strong"};
        for (int i = 0; i < 4; ++i)
            cv::imwrite(export_dir + "/person_" + names[i] + ".jpg", person.textures[i].image,
                        {cv::IMWRITE_JPEG_QUALITY, 88});
        std::ofstream j(export_dir + "/scene.json");
        j << "{\"pivot_height\":" << g.pivot_height() << ",\"box\":[" << g.box_width << ',' << g.box_depth << ','
          << g.box_height << "],\"camera_up\":" << g.frame_half_height + g.camera_above_frame_top
          << ",\"camera_forward\":" << g.camera_forward << ",\"hfov\":" << g.camera_hfov_deg
          << ",\"fan_radius\":" << g.fan_radius << ",\"person\":{\"w\":" << person.textures[0].image.cols
          << ",\"h\":" << person.textures[0].image.rows << ",\"face_px\":[" << person.face_px.x << ','
          << person.face_px.y << "],\"mm_per_px\":" << person.mm_per_px << "}}\n";
        return 0;
    }
    Simulation sim(o);
    std::vector<Sample> s;
    if (!sim.run(&s)) {
        std::fprintf(stderr, "twin: %s\n", sim.error().c_str());
        return 2;
    }
    if (!csv.empty()) {
        std::ofstream f(csv);
        f << "t,present,face_x,face_y,face_z,eyes,pan_cmd,pan,tilt_cmd,tilt,detected,status,ear_l,ear_r,fan,count,"
             "aim_error_deg,fan_miss_mm,infer_ms\n";
        for (auto& x : s)
            f << x.t << ',' << x.person.present << ',' << x.person.face.x << ',' << x.person.face.y << ','
              << x.person.face.z << ',' << eyes_name(x.person.eyes) << ',' << x.pan_cmd << ',' << x.pan << ','
              << x.tilt_cmd << ',' << x.tilt << ',' << x.detected << ',' << x.status << ',' << x.ear_l << ','
              << x.ear_r << ',' << x.fan << ',' << x.count << ',' << x.aim_error_deg << ',' << x.fan_miss_mm << ','
              << x.infer_ms << '\n';
    }

    auto aim = [](const Sample& x) { return x.aim_error_deg; };
    auto det = [](const Sample& x) { return x.detected ? 1.0 : 0.0; };
    std::vector<Check> c;
    auto add = [&](std::string n, std::string v, std::string l, bool p) { c.push_back({n, v, l, p}); };

    double t_acq = first(s, 0, [](const Sample& x) { return x.detected && x.aim_error_deg < 6; });
    add("1 acquire: face centred (aim < 6 deg) after boot", fmt("%.1f s", t_acq), "< 5 s", t_acq < 5);
    auto sway = collect(s, 8, 18, aim);
    auto miss_of = [](const Sample& x) { return x.fan_miss_mm; };
    add("2 sway +-15 cm: camera aim error RMS (info)", fmt("%.1f deg", rms(sway)), "-", true);
    add("2 sway: fan-axis miss RMS (info)", fmt("%.0f mm", rms(collect(s, 8, 18, miss_of))), "-", true);
    add("2 sway: aim error max (half FOV = 30 deg)", fmt("%.1f deg", maxv(sway)), "< 22 deg", maxv(sway) < 22);
    add("2 sway: face detected", fmt("%.0f %%", 100 * mean(collect(s, 6, 18, det))), "> 95 %",
        mean(collect(s, 6, 18, det)) > 0.95);
    add("3 lean in to 42 cm: face detected", fmt("%.0f %%", 100 * mean(collect(s, 18, 22, det))), "> 95 %",
        mean(collect(s, 18, 22, det)) > 0.95);
    auto fan_ok = [](const std::vector<Sample>& s, double a, double b) {
        for (auto& x : s)
            if (x.t >= a && x.t < b && x.fan) return false;
        return true;
    };
    add("4 eyes open while tracking: fan stays off (0-24 s)", fan_ok(s, 0, 24) ? "off" : "ON", "off", fan_ok(s, 0, 24));
    double on1 = first(s, 24, [](const Sample& x) { return x.fan; }) - 24;
    add("5 eyes closed at 24 s: fan ON after", fmt("%.2f s", on1), "1.5 - 2.0 s", on1 >= 1.5 && on1 <= 2.0);
    double off1 = first(s, 27, [](const Sample& x) { return !x.fan; }) - 27;
    add("5 eyes open at 27 s: fan OFF after", fmt("%.2f s", off1), "< 0.3 s", off1 < 0.3);
    int count28 = -1;
    for (auto& x : s)
        if (x.t >= 28) {
            count28 = x.count;
            break;
        }
    add("5 drowsy count after the first episode", std::to_string(count28), "1", count28 == 1);
    auto vib = collect(s, 25.6, 27, det);
    add("6 fan vibration (camera shake): face detected", fmt("%.0f %%", 100 * mean(vib)), "> 90 %", mean(vib) > 0.9);
    double off2 = first(s, 33, [](const Sample& x) { return !x.fan; }) - 33;
    add("7 light squint in the wind (EAR 0.23): fan OFF after", fmt("%.2f s", off2), "< 0.3 s", off2 < 0.3);
    auto strong = collect(s, 41.5, 45, [](const Sample& x) { return x.fan ? 1.0 : 0.0; });
    add("8 strong squint (EAR 0.18) after drowsy: fan stays ON", fmt("%.0f %% of time", 100 * mean(strong)),
        "(risk check)", true);
    add("9 walks away: fan off while away (48-58 s)", fan_ok(s, 48, 58) ? "off" : "ON", "off", fan_ok(s, 48, 58));
    double home = first(s, 50, [](const Sample& x) { return std::fabs(x.pan - 90) < 1 && std::fabs(x.tilt - 90) < 1; });
    add("9 head returns to centre after losing the face", fmt("t = %.1f s", home), "50 - 58 s", home > 50 && home < 58);
    double reacq = first(s, 58, [](const Sample& x) { return x.detected && x.aim_error_deg < 6; }) - 58;
    add("10 person returns: re-centred after", fmt("%.1f s", reacq), "< 4 s", reacq < 4);
    auto miss = collect(s, 4, 6, miss_of);
    add("11 fan axis passes the face at (seated, settled)", fmt("%.0f mm", mean(miss)), "< 60 mm (fan radius)",
        mean(miss) < 60);
    auto inf = collect(s, 0, 1e9, [](const Sample& x) { return x.infer_ms > 0 ? x.infer_ms : NAN; });
    add("   inference time on this machine (mean)", fmt("%.1f ms", mean(inf)), "-", true);

    int failed = 0;
    std::printf("\nH2WAKE digital twin report (%zu frames, %.0f s, latency %d frames, slew %.0f deg/s)\n", s.size(),
                s.empty() ? 0 : s.back().t, o.latency_frames, o.servo_slew_dps);
    std::printf("%-58s %-16s %-22s %s\n", "check", "value", "limit", "result");
    for (auto& x : c) {
        std::printf("%-58s %-16s %-22s %s\n", x.name.c_str(), x.value.c_str(), x.limit.c_str(), x.pass ? "PASS" : "FAIL");
        failed += !x.pass;
    }
    std::printf("\n%d of %zu checks failed\n", failed, c.size());
    return failed ? 1 : 0;
}
