// Thread-safe logger: stdout + rotating file (logs/h2wake.log, 2 MB x 5).
#pragma once

#include <string>

namespace h2wake::log {

enum class Level { Debug = 0, Info, Warn, Error };

bool parse_level(const std::string& name, Level* out);
// file_dir empty -> console only.  Returns false if the file could not be opened.
bool init(Level level, const std::string& file_dir);
void write(Level level, const char* tag, const char* fmt, ...)
#if defined(__GNUC__)
    __attribute__((format(printf, 3, 4)))
#endif
    ;
void shutdown();

}  // namespace h2wake::log

#define LOG_D(tag, ...) ::h2wake::log::write(::h2wake::log::Level::Debug, tag, __VA_ARGS__)
#define LOG_I(tag, ...) ::h2wake::log::write(::h2wake::log::Level::Info, tag, __VA_ARGS__)
#define LOG_W(tag, ...) ::h2wake::log::write(::h2wake::log::Level::Warn, tag, __VA_ARGS__)
#define LOG_E(tag, ...) ::h2wake::log::write(::h2wake::log::Level::Error, tag, __VA_ARGS__)
