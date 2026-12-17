// Non-blocking serial port (POSIX termios), behind an interface for tests.
#pragma once

#include <functional>
#include <memory>
#include <string>

namespace h2wake {

class SerialPort {
public:
    enum : long { kWouldBlock = -2, kError = -1 };
    virtual ~SerialPort() = default;
    // Bytes written, kWouldBlock if the output buffer is full, kError on failure.
    virtual long write(const char* data, size_t len) = 0;
    // Bytes read (0 = nothing waiting), kError on failure / device gone.
    virtual long read(char* buf, size_t cap) = 0;
    virtual std::string last_error() const = 0;
};

using SerialFactory =
    std::function<std::unique_ptr<SerialPort>(const std::string& path, std::string* error)>;

// 115200 8N1 raw, exclusive.  Returns nullptr and sets *error on failure.
std::unique_ptr<SerialPort> open_serial(const std::string& path, std::string* error);

}  // namespace h2wake
