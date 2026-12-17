// Inference benchmark (run on the Pi to tune threads/pinning):
//   cpp/build/h2wake_bench [image.png] [--threads N] [--frames N] [--no-pin] [--spin]
// Reports full detection+landmark time and tracked (landmark only) time.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>

#include "affinity.hpp"
#include "face_mesh.hpp"

using namespace h2wake;

static double now_ms() {
    using namespace std::chrono;
    return duration<double, std::milli>(steady_clock::now().time_since_epoch()).count();
}

static void report(const char* name, std::vector<double> v) {
    std::sort(v.begin(), v.end());
    double sum = 0;
    for (double x : v) sum += x;
    std::printf("%-22s mean %6.2f ms  p50 %6.2f  p95 %6.2f  max %6.2f  (%.1f fps)\n", name, sum / v.size(),
                v[v.size() / 2], v[v.size() * 95 / 100], v.back(), 1000.0 * v.size() / sum);
}

int main(int argc, char** argv) {
    std::string image = std::string(H2WAKE_SOURCE_DIR) + "/tests/data/astronaut_640.png";
    FaceMeshOptions opt;
    opt.model_dir = std::string(H2WAKE_SOURCE_DIR) + "/models";
    int frames = 100;
    bool pin = true;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--threads" && i + 1 < argc) opt.threads = std::atoi(argv[++i]);
        else if (a == "--frames" && i + 1 < argc) frames = std::atoi(argv[++i]);
        else if (a == "--no-pin") pin = false;
        else if (a == "--spin") opt.spin = true;
        else image = a;
    }
    CorePlan plan;
    bool pinned = pin && cpu_count() >= 4 && pin_current_thread(plan.inference, "h2w-bench");
    std::printf("threads=%d spin=%d pinned=%s cpus=%d image=%s\n", opt.threads, opt.spin,
                pinned ? describe(plan.inference).c_str() : "no", cpu_count(), image.c_str());
    cv::Mat img = cv::imread(image);
    if (img.empty()) {
        std::fprintf(stderr, "cannot read %s\n", image.c_str());
        return 1;
    }
    double t0 = now_ms();
    FaceMesh mesh(opt);
    std::printf("model load %.0f ms\n", now_ms() - t0);
    std::vector<double> full, tracked;
    for (int i = 0; i < 5; ++i) mesh.process(img);  // warm-up
    for (int i = 0; i < frames; ++i) {
        mesh.reset_tracking();
        double s = now_ms();
        auto r = mesh.process(img);
        full.push_back(now_ms() - s);
        if (!r.face) {
            std::fprintf(stderr, "no face found in %s\n", image.c_str());
            return 1;
        }
    }
    for (int i = 0; i < frames; ++i) {
        double s = now_ms();
        mesh.process(img);
        tracked.push_back(now_ms() - s);
    }
    report("detect + landmarks", full);
    report("tracked (landmarks)", tracked);
    return 0;
}
