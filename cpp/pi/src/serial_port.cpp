#include "serial_port.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

namespace h2wake {
namespace {

class PosixSerial : public SerialPort {
public:
    explicit PosixSerial(int fd) : fd_(fd) {}
    ~PosixSerial() override { ::close(fd_); }

    long write(const char* data, size_t len) override {
        ssize_t n = ::write(fd_, data, len);
        if (n >= 0) return n;
        if (errno == EAGAIN || errno == EWOULDBLOCK) return kWouldBlock;
        error_ = std::strerror(errno);
        return kError;
    }

    long read(char* buf, size_t cap) override {
        ssize_t n = ::read(fd_, buf, cap);
        if (n > 0) return n;
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return 0;
        if (n == 0) return 0;  // no data (non-blocking tty)
        error_ = std::strerror(errno);
        return kError;
    }

    std::string last_error() const override { return error_; }

private:
    int fd_;
    std::string error_;
};

}  // namespace

std::unique_ptr<SerialPort> open_serial(const std::string& path, std::string* error) {
    int fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        *error = "could not open " + path + ": " + std::strerror(errno);
        return nullptr;
    }
    if (::flock(fd, LOCK_EX | LOCK_NB) != 0) {
        *error = path + " is in use by another program (H2WAKE or pico_cli already running?)";
        ::close(fd);
        return nullptr;
    }
#ifdef TIOCEXCL
    ::ioctl(fd, TIOCEXCL);
#endif
    termios tio{};
    if (::tcgetattr(fd, &tio) != 0) {
        *error = path + " is not a serial port: " + std::strerror(errno);
        ::close(fd);
        return nullptr;
    }
    ::cfmakeraw(&tio);
    tio.c_cflag |= CLOCAL | CREAD;
    tio.c_cflag &= ~(CSTOPB | PARENB | CSIZE);
#ifdef CRTSCTS
    tio.c_cflag &= ~CRTSCTS;
#endif
    tio.c_cflag |= CS8;
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    ::cfsetispeed(&tio, B115200);
    ::cfsetospeed(&tio, B115200);
    if (::tcsetattr(fd, TCSANOW, &tio) != 0) {
        *error = "could not configure " + path + ": " + std::strerror(errno);
        ::close(fd);
        return nullptr;
    }
    ::tcflush(fd, TCIOFLUSH);
    return std::make_unique<PosixSerial>(fd);
}

}  // namespace h2wake
