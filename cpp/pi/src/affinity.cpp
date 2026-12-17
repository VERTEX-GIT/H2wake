#include "affinity.hpp"

#include <pthread.h>
#include <thread>

#if defined(__linux__)
#include <sched.h>
#endif

namespace h2wake {

int cpu_count() {
    unsigned n = std::thread::hardware_concurrency();
    return n ? static_cast<int>(n) : 1;
}

bool pin_current_thread(const std::vector<int>& cores, const std::string& name) {
#if defined(__linux__)
    pthread_setname_np(pthread_self(), name.substr(0, 15).c_str());
    if (cores.empty()) return true;
    cpu_set_t set;
    CPU_ZERO(&set);
    int n = cpu_count();
    bool any = false;
    for (int c : cores)
        if (c >= 0 && c < n) {
            CPU_SET(c, &set);
            any = true;
        }
    if (!any) return false;
    return pthread_setaffinity_np(pthread_self(), sizeof set, &set) == 0;
#elif defined(__APPLE__)
    pthread_setname_np(name.c_str());
    (void)cores;
    return false;  // macOS has no hard affinity
#else
    (void)cores;
    (void)name;
    return false;
#endif
}

std::string describe(const std::vector<int>& cores) {
    std::string s;
    for (size_t i = 0; i < cores.size(); ++i) s += (i ? "," : "") + std::to_string(cores[i]);
    return s.empty() ? "any" : s;
}

}  // namespace h2wake
