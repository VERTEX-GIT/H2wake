#include "pico_link.hpp"

#include <chrono>
#include <cstdlib>
#include <cstring>

#include "log.hpp"

namespace h2wake {

static double monotonic() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

PicoLink::PicoLink(std::string port, SerialFactory factory, std::function<double()> clock)
    : port_name_(std::move(port)), factory_(std::move(factory)),
      clock_(clock ? std::move(clock) : monotonic) {
    connect();
}

bool PicoLink::connect() {
    double now = clock_();
    std::string error;
    port_ = factory_(port_name_, &error);
    if (!port_) {
        next_reconnect_ = now + kReconnectInterval;
        if (error != last_error_) {
            LOG_E("h2wake.pico", "Pico UART %s unavailable: %s (retrying every %.0fs)",
                  port_name_.c_str(), error.c_str(), kReconnectInterval);
            last_error_ = error;
        }
        return false;
    }
    if (ever_connected_ || !last_error_.empty()) ++stats_.reconnects;
    ever_connected_ = true;
    last_error_.clear();
    reader_.reset();
    next_ping_ = now;
    LOG_I("h2wake.pico", "Pico UART open: %s @ 115200 8N1", port_name_.c_str());
    return true;
}

void PicoLink::drop(const std::string& why) {
    ++stats_.errors;
    LOG_E("h2wake.pico", "Pico UART error on %s: %s -> reconnecting", port_name_.c_str(), why.c_str());
    last_error_ = why;
    port_.reset();
    next_reconnect_ = clock_() + kReconnectInterval;
}

void PicoLink::close() { port_.reset(); }

bool PicoLink::write_payload(const char* payload) {
    if (!port_) return false;
    char buf[128];
    size_t len = payload[0] == 'H' ? proto::state_frame(payload, seq_++, buf, sizeof buf) : proto::frame(payload, buf, sizeof buf);
    if (!len) return false;
    long n = port_->write(buf, len);
    if (n == SerialPort::kWouldBlock || (n >= 0 && static_cast<size_t>(n) < len)) {
        ++stats_.dropped;  // partial line: the next packet's leading \n resyncs
        return false;
    }
    if (n < 0) {
        drop(port_->last_error());
        return false;
    }
    ++stats_.sent;
    return true;
}

bool PicoLink::due(char code, bool force) {
    double now = clock_();
    if (!force && code == last_code_ && now < next_send_) return false;
    next_send_ = now + kSendInterval;
    return true;
}

void PicoLink::send_state(char code, bool face, double x, double y, uint32_t count, bool force) {
    poll();
    if (!proto::valid_state_code(code)) code = 'N';
    if (!face && code != 'S') code = 'N';
    if (!due(code, force)) return;
    char payload[48];
    proto::state_payload(code, face, x, y, count, payload, sizeof payload);
    // A state change that did not go out is retried on the next call.
    last_code_ = write_payload(payload) ? code : 0;
}

void PicoLink::request(const char* payload) {
    poll();
    write_payload(payload);
}

void PicoLink::poll() {
    double now = clock_();
    if (!port_) {
        if (now >= next_reconnect_) connect();
        if (!port_) return;
    }
    if (now >= next_ping_) {
        next_ping_ = now + kPingInterval;
        write_payload("P");
        if (!port_) return;
    }
    if (pose_poll_ && now >= next_pose_) {
        next_pose_ = now + kPoseInterval;
        write_payload("S");
        if (!port_) return;
        if (!firmware_.empty() && now >= next_show_) {
            next_show_ = now + (dirs_known_ ? 10.0 : 3.0);  // limits may change ("set ...")
            write_payload("show");
            if (!port_) return;
        }
    }
    char buf[256];
    for (int round = 0; round < 8; ++round) {
        long n = port_->read(buf, sizeof buf);
        if (n < 0) {
            drop(port_->last_error());
            return;
        }
        if (n == 0) break;
        uint32_t ms = static_cast<uint32_t>(static_cast<long long>(now * 1000));
        for (long i = 0; i < n; ++i) {
            const char* line = reader_.push(static_cast<uint8_t>(buf[i]), ms);
            if (!line) continue;
            char copy[516];
            std::snprintf(copy, sizeof copy, "%s", line);
            char* payload = proto::unframe(copy);
            if (!payload) {
                ++stats_.rx_bad;
                continue;
            }
            ++stats_.rx_lines;
            last_reply_ = now;
            handle(payload);
        }
    }
}

void PicoLink::handle(const char* payload) {
    char value[32];
    if (std::strncmp(payload, "PONG", 4) == 0) {
        std::string fw = proto::field(payload, "fw", value, sizeof value) ? value : "";
        std::string proto_v = proto::field(payload, "proto", value, sizeof value) ? value : "";
        if (fw != firmware_) {
            firmware_ = fw;
            LOG_I("h2wake.pico", "Pico firmware %s replied (protocol %s)", fw.c_str(), proto_v.c_str());
            if (proto_v != std::to_string(proto::kVersion))
                LOG_W("h2wake.pico", "Pico protocol %s != Pi protocol %d: upload the current Pico firmware",
                      proto_v.c_str(), proto::kVersion);
        }
        if (proto::field(payload, "state", value, sizeof value)) pico_state_ = value;
    } else if (std::strncmp(payload, "LOG ", 4) == 0) {
        LOG_I("h2wake.pico", "[PICO] %s", payload + 4);
    } else if (std::strncmp(payload, "STAT", 4) == 0) {
        if (proto::field(payload, "state", value, sizeof value)) pico_state_ = value;
        char pan[16], tilt[16], fan[8];
        if (proto::field(payload, "pan", pan, sizeof pan) && proto::field(payload, "tilt", tilt, sizeof tilt)) {
            pose_.pan = std::atof(pan);
            pose_.tilt = std::atof(tilt);
            pose_.fan = proto::field(payload, "fan", fan, sizeof fan) && fan[0] == '1';
            pose_.valid = true;
            pose_.at = clock_();
        }
    } else if (std::strncmp(payload, "OK pan={", 8) == 0) {
        // show: "OK pan={'gpio': 14, 'direction': -1, ...} tilt={...} oled=..."
        auto value = [&](const char* axis, const char* key, double* out) {
            const char* a = std::strstr(payload, axis);
            const char* end = a ? std::strchr(a, '}') : nullptr;
            const char* d = a ? std::strstr(a, key) : nullptr;
            if (!d || (end && d > end)) return false;
            *out = std::atof(d + std::strlen(key));
            return true;
        };
        double pd = 1, td = 1;
        if (value(" pan={", "'direction': ", &pd) && value(" tilt={", "'direction': ", &td)) {
            pose_.pan_dir = pd < 0 ? -1 : 1;
            pose_.tilt_dir = td < 0 ? -1 : 1;
            dirs_known_ = true;
        }
        Pose l = pose_;
        if (value(" pan={", "'min': ", &l.pan_min) && value(" pan={", "'center': ", &l.pan_center) &&
            value(" pan={", "'max': ", &l.pan_max) && value(" tilt={", "'min': ", &l.tilt_min) &&
            value(" tilt={", "'center': ", &l.tilt_center) && value(" tilt={", "'max': ", &l.tilt_max) &&
            value(" pan={", "'pulse_0_us': ", &l.pan_p0) && value(" pan={", "'pulse_180_us': ", &l.pan_p180) &&
            value(" pan={", "'trim_us': ", &l.pan_trim) && value(" tilt={", "'pulse_0_us': ", &l.tilt_p0) &&
            value(" tilt={", "'pulse_180_us': ", &l.tilt_p180) && value(" tilt={", "'trim_us': ", &l.tilt_trim)) {
            l.limits_known = true;
            pose_ = l;
        }
    }
}

PicoLink::Pose PicoLink::pose() const {
    Pose p = pose_;
    if (p.valid && (status() != Status::Ok || clock_() - p.at > 1.0)) p.valid = false;
    return p;
}

PicoLink::Status PicoLink::status() const {
    if (!port_) return Status::Offline;
    if (last_reply_ < 0 || clock_() - last_reply_ > kReplyTimeout) return Status::NoReply;
    return Status::Ok;
}

std::string PicoLink::describe() const {
    switch (status()) {
        case Status::Ok: return pico_state_.empty() ? "OK" : "OK " + pico_state_;
        case Status::NoReply: return "TX ONLY / NO REPLY";
        case Status::Offline: return "OFFLINE";
    }
    return "?";
}

}  // namespace h2wake
