// Pi side of the Pico UART link (protocol 4, see protocol.hpp).
//   * one state packet "H <code> <x> <y> <count> <seq>*CCCC": servos, fan (code D) and OLED
//   * sent at once when the state code changes, otherwise every 70 ms
//     (the Pico turns the fan off after 1.2 s without packets)
//   * never blocks: non-blocking writes and reads
//   * retries the port every 2 s when it is missing or fails
//   * "P" ping every 2 s; status from PONG replies
#pragma once

#include <functional>
#include <memory>
#include <string>

#include "protocol.hpp"
#include "serial_port.hpp"

namespace h2wake {

class PicoLink {
public:
    static constexpr double kSendInterval = 0.07;
    static constexpr double kReconnectInterval = 2.0;
    static constexpr double kPingInterval = 2.0;
    static constexpr double kReplyTimeout = 5.0;

    enum class Status { Offline, NoReply, Ok };

    struct Stats {
        long sent = 0, dropped = 0, errors = 0, reconnects = 0, rx_lines = 0, rx_bad = 0;
    };

    PicoLink(std::string port, SerialFactory factory = open_serial,
             std::function<double()> clock = nullptr);

    // code: N I O C A D S.  x/y: unmirrored face offset -1..1 (ignored without a face).
    void send_state(char code, bool face, double x_error, double y_error, uint32_t count, bool force = false);
    void request(const char* payload);
    void poll();  // reconnect, ping, read replies
    void close();

    Status status() const;
    std::string describe() const;
    const Stats& stats() const { return stats_; }
    const std::string& firmware() const { return firmware_; }

private:
    bool connect();
    void drop(const std::string& why);
    bool write_payload(const char* payload);
    bool due(char code, bool force);
    void handle(const char* payload);

    std::string port_name_;
    SerialFactory factory_;
    std::function<double()> clock_;
    std::unique_ptr<SerialPort> port_;
    proto::LineReader<256> reader_{50};  // STAT/help/show replies exceed 128 chars
    double next_send_ = 0, next_reconnect_ = 0, next_ping_ = 0, last_reply_ = -1;
    std::string firmware_, pico_state_, last_error_;
    bool ever_connected_ = false;
    uint16_t seq_ = 0;
    char last_code_ = 0;
    Stats stats_;
};

}  // namespace h2wake
