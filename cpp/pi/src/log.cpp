#include "log.hpp"

#include <cstdarg>
#include <cstdio>
#include <ctime>
#include <mutex>
#include <sys/stat.h>
#include <sys/time.h>

namespace h2wake::log {
namespace {

constexpr long kMaxBytes = 2'000'000;
constexpr int kBackups = 5;

std::mutex mu;
Level min_level = Level::Info;
std::string path;
FILE* file = nullptr;

const char* name(Level l) {
    switch (l) {
        case Level::Debug: return "DEBUG";
        case Level::Info: return "INFO";
        case Level::Warn: return "WARNING";
        case Level::Error: return "ERROR";
    }
    return "?";
}

void rotate() {
    if (!file || std::ftell(file) < kMaxBytes) return;
    std::fclose(file);
    for (int i = kBackups - 1; i >= 1; --i)
        std::rename((path + "." + std::to_string(i)).c_str(), (path + "." + std::to_string(i + 1)).c_str());
    std::rename(path.c_str(), (path + ".1").c_str());
    file = std::fopen(path.c_str(), "a");
}

}  // namespace

bool parse_level(const std::string& text, Level* out) {
    if (text == "DEBUG") *out = Level::Debug;
    else if (text == "INFO") *out = Level::Info;
    else if (text == "WARNING") *out = Level::Warn;
    else if (text == "ERROR") *out = Level::Error;
    else return false;
    return true;
}

bool init(Level level, const std::string& dir) {
    std::lock_guard<std::mutex> lock(mu);
    min_level = level;
    if (dir.empty()) return true;
    ::mkdir(dir.c_str(), 0755);
    path = dir + "/h2wake.log";
    file = std::fopen(path.c_str(), "a");
    return file != nullptr;
}

void write(Level level, const char* tag, const char* fmt, ...) {
    if (level < min_level) return;
    char message[1024];
    va_list args;
    va_start(args, fmt);
    std::vsnprintf(message, sizeof message, fmt, args);
    va_end(args);

    timeval tv;
    gettimeofday(&tv, nullptr);
    std::tm tm;
    localtime_r(&tv.tv_sec, &tm);
    char stamp[32];
    std::strftime(stamp, sizeof stamp, "%Y-%m-%d %H:%M:%S", &tm);

    std::lock_guard<std::mutex> lock(mu);
    std::printf("%s,%03d %-7s %s: %s\n", stamp, int(tv.tv_usec / 1000), name(level), tag, message);
    std::fflush(stdout);
    if (file) {
        std::fprintf(file, "%s,%03d %-7s %s: %s\n", stamp, int(tv.tv_usec / 1000), name(level), tag, message);
        std::fflush(file);
        rotate();
    }
}

void shutdown() {
    std::lock_guard<std::mutex> lock(mu);
    if (file) std::fclose(file);
    file = nullptr;
}

}  // namespace h2wake::log
