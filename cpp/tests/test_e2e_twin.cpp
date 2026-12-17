// Digital twin (cpp/twin, docs/DIGITAL_TWIN.md) in short scenarios: the 3MF
// geometry, rendered camera, real FaceMesh/Monitor/PicoLink and Pico core.
#include <cmath>

#include "check.hpp"
#include "twin.hpp"

using namespace h2wake::twin;

namespace {
Options base(double duration, std::function<PersonState(double)> script) {
    Options o;
    o.source_dir = H2WAKE_SOURCE_DIR;
    o.duration = duration;
    o.script = std::move(script);
    return o;
}
const Sample& at(const std::vector<Sample>& s, double t) {
    for (auto& x : s)
        if (x.t >= t) return x;
    return s.back();
}
PersonState seated_then_closed(double t) {
    PersonState p;
    p.face = {80, 600, 420};
    if (t >= 6 && t < 9) p.eyes = Eyes::Closed;
    return p;
}
}  // namespace

TEST(twin_kinematics_match_the_cad) {
    Kinematics k;
    std::string err;
    CHECK(k.g.load(std::string(H2WAKE_SOURCE_DIR) + "/twin/assets/geometry.ini", &err));
    CHECK(std::fabs(k.g.pivot_height() - 191.5) < 0.1);
    Frame c = k.camera(90, 90);
    CHECK(std::fabs(c.pos.z - (191.5 + 70 + 45)) < 0.1);
    // Larger pan turns the camera to its right, larger tilt pitches it down.
    CHECK(k.camera(100, 90).fwd.x > 0.1);
    CHECK(k.camera(90, 100).fwd.z < -0.1);
}

TEST(twin_tracks_face_and_fan_follows_closed_eyes) {
    Simulation sim(base(10, seated_then_closed));
    std::vector<Sample> s;
    CHECK(sim.run(&s));
    CHECK(at(s, 5.5).detected);
    CHECK(at(s, 5.5).aim_error_deg < 6);
    CHECK(!at(s, 5.5).fan);
    CHECK(!at(s, 7.4).fan);  // 1.4 s closed: not yet
    CHECK(at(s, 8.0).fan);   // 2.0 s closed: drowsy
    CHECK(!at(s, 9.4).fan);  // eyes open again
    CHECK(at(s, 9.4).count == 1);
}

TEST(twin_fan_aim_offset_puts_the_airflow_on_the_face) {
    auto seated = [](double) { return PersonState{}; };
    Simulation plain(base(6, seated));
    Options o = base(6, seated);
    o.fan_aim_offset = 115;
    Simulation aimed(o);
    std::vector<Sample> a, b;
    CHECK(plain.run(&a) && aimed.run(&b));
    CHECK(at(a, 5.8).fan_miss_mm > 100);  // camera centred: airflow at the chin
    CHECK(at(b, 5.8).fan_miss_mm < 60);   // within the fan radius
    CHECK(at(b, 5.8).detected);
}

TEST(twin_reversed_pan_mount_needs_direction_flag) {
    auto off_centre = [](double) {
        PersonState p;
        p.face = {180, 600, 420};
        return p;
    };
    Options wrong = base(6, off_centre);
    wrong.pan_sign = -1;  // servo mounted the other way round
    Options fixed = wrong;
    fixed.pan_direction = -1;  // `set pan direction -1` in the Pico calibration
    Simulation w(wrong), f(fixed);
    std::vector<Sample> a, b;
    CHECK(w.run(&a) && f.run(&b));
    CHECK(!at(a, 5.8).detected || at(a, 5.8).aim_error_deg > 10);  // runs away from the face
    CHECK(at(b, 5.8).detected && at(b, 5.8).aim_error_deg < 6);
}
