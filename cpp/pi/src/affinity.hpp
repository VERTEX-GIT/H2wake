// CPU core pinning for the Pi 4B's 4 cores.
//   core 0: camera capture     core 1: control loop + UI
//   cores 2-3: inference (ONNX Runtime threads inherit this mask)
#pragma once

#include <string>
#include <vector>

namespace h2wake {

struct CorePlan {
    std::vector<int> capture{0};
    std::vector<int> control{1};
    std::vector<int> inference{2, 3};
};

int cpu_count();
// Pins the calling thread (Linux; no-op elsewhere) and names it.
bool pin_current_thread(const std::vector<int>& cores, const std::string& name);
std::string describe(const std::vector<int>& cores);

}  // namespace h2wake
