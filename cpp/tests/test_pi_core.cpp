// Pi app logic without camera/AI: config, drowsiness, Pico link (protocol 3).
#include <chrono>
#include <cstdio>
#include <cstring>
#include <thread>
#include <unistd.h>
#include <deque>
#include <fstream>
#include <string>
#include <vector>

#include "check.hpp"
#include "config.hpp"
#include "drowsiness.hpp"
#include "pico_link.hpp"

using namespace h2wake;

// ---- config -----------------------------------------------------------------
static std::string write_tmp(const std::string& text) {
    static int n = 0;
    std::string path = "/tmp/h2wake_test_" + std::to_string(::getpid()) + "_" + std::to_string(n++) + ".conf";
    std::ofstream(path) << text;
    return path;
}

TEST(config_defaults_without_file) {
    const char* argv[] = {"h2wake"};
    auto r = parse_args(1, argv, "/nonexistent.conf");
    CHECK(r.problems.empty());
    CHECK_NEAR(r.settings.ear_threshold, 0.20, 1e-9);
    CHECK_NEAR(r.settings.drowsy_time, 1.5, 1e-9);
    CHECK_EQ(r.settings.threads, 2);
}

TEST(config_file_then_cli) {
    auto path = write_tmp("[h2wake]\ncamera = 1\ngpio = 17\near_threshold = 0.18  # note\ndrowsy_time = 2\n"
                          "headless = yes\nmodel_path = x.task\nallow_download = true\n");
    const char* argv[] = {"h2wake", "--config", path.c_str(), "--drowsy-time", "1.0", "--no-pin"};
    auto r = parse_args(6, argv, "unused");
    CHECK(r.problems.empty());
    CHECK_EQ(r.settings.camera, std::string("1"));
    CHECK_NEAR(r.settings.ear_threshold, 0.18, 1e-9);
    CHECK_NEAR(r.settings.drowsy_time, 1.0, 1e-9);  // CLI wins
    CHECK(r.settings.headless);
    CHECK(!r.settings.pin_cores);
    std::remove(path.c_str());
}

TEST(config_problems_reported) {
    auto path = write_tmp("[h2wake]\near_threshold = abc\nunknown_key = 1\n");
    const char* argv[] = {"h2wake", "--config", path.c_str(), "--camera", "usb", "--threads", "9"};
    auto r = parse_args(7, argv, "unused");
    std::string all;
    for (auto& p : r.problems) all += p + "\n";
    CHECK(all.find("ear_threshold") != std::string::npos);
    CHECK(all.find("unknown setting") != std::string::npos);
    CHECK(all.find("camera must be") != std::string::npos);
    CHECK(all.find("threads") != std::string::npos);
    std::remove(path.c_str());
}

TEST(config_example_file_is_valid) {
    const char* argv[] = {"h2wake"};
    auto r = parse_args(1, argv, std::string(H2WAKE_SOURCE_DIR) + "/../h2wake.conf.example");
    CHECK(r.problems.empty());
    CHECK_EQ(r.settings.pico_port, std::string("/dev/serial0"));
}

// ---- drowsiness -------------------------------------------------------------
TEST(drowsy_after_configured_time) {
    DrowsinessDetector d(0.2, 1.5);
    Assessment a;
    for (double t = 0; t <= 1.4 + 1e-9; t += 0.1) a = d.update(0.1, 0.1, t);
    CHECK(a.status == Status::EyesClosed);
    a = d.update(0.1, 0.1, 1.5);
    CHECK(a.drowsy());
    CHECK(d.update(0.3, 0.3, 1.6).status == Status::Awake);
}

TEST(drowsy_one_eye_invalid_gap) {
    DrowsinessDetector d(0.2, 1.0, 0.5);
    CHECK(d.update(0.1, 0.3, 0).status == Status::OneEyeClosed);
    CHECK(d.update(NAN, 0.3, 0.1).status == Status::InvalidEar);
    for (double t = 0.2; t < 1.0; t += 0.1) d.update(0.1, 0.1, t);
    auto a = d.update(0.1, 0.1, 2.0);  // 1 s gap restarts the timer
    CHECK(a.status == Status::EyesClosed);
    CHECK_NEAR(a.closed_duration, 0.0, 1e-9);
    CHECK(d.no_face(2.1).status == Status::NoFace);
}

TEST(ear_values) {
    std::array<face::Point, 6> eye = {{{0, 0}, {3, 3}, {7, 3}, {10, 0}, {7, 0}, {3, 0}}};
    CHECK_NEAR(ear(eye), 0.3, 1e-9);
    std::array<face::Point, 6> flat{};
    CHECK(std::isnan(ear(flat)));
}

// ---- Pico link ----------------------------------------------------------------
struct Wire {
    std::string written;
    std::string incoming;
    bool fail_write = false, would_block = false, fail_read = false, gone = false;
    int opens = 0;
};

class FakePort : public SerialPort {
public:
    explicit FakePort(Wire* w) : w_(w) {}
    long write(const char* d, size_t n) override {
        if (w_->fail_write) {
            w_->fail_write = false;
            return kError;
        }
        if (w_->would_block) {
            w_->would_block = false;
            return kWouldBlock;
        }
        w_->written.append(d, n);
        return long(n);
    }
    long read(char* buf, size_t cap) override {
        if (w_->fail_read) {
            w_->fail_read = false;
            return kError;
        }
        size_t n = std::min(cap, w_->incoming.size());
        std::memcpy(buf, w_->incoming.data(), n);
        w_->incoming.erase(0, n);
        return long(n);
    }
    std::string last_error() const override { return "I/O error"; }

private:
    Wire* w_;
};

struct LinkRig {
    Wire wire;
    double t = 1000;
    PicoLink link{"/dev/serial0",
                  [this](const std::string&, std::string* err) -> std::unique_ptr<SerialPort> {
                      if (wire.gone) {
                          *err = "No such file or directory";
                          return nullptr;
                      }
                      ++wire.opens;
                      return std::make_unique<FakePort>(&wire);
                  },
                  [this] { return t; }};
    int count(const std::string& payload) {
        std::string needle = "\n" + payload + (payload[0] == 'H' ? " " : "*");
        int n = 0;
        for (size_t p = wire.written.find(needle); p != std::string::npos; p = wire.written.find(needle, p + 1)) ++n;
        return n;
    }
};

TEST(link_rate_limit_and_ping) {
    LinkRig r;
    for (int i = 0; i < 10; ++i) {
        r.link.send_state('A', true, 5.0, -0.25, 0);
        r.t += 0.01;
    }
    CHECK_EQ(r.count("H A 1000 -250 0"), 2);  // same state: every 70 ms
    CHECK_EQ(r.count("P"), 1);
    r.link.send_state('D', true, 5.0, -0.25, 1);  // state change: at once
    CHECK_EQ(r.count("H D 1000 -250 1"), 1);
    r.t += 0.01;
    r.link.send_state('A', false, 0.3, 0.3, 1);  // no face -> N 2000 2000
    CHECK_EQ(r.count("H N 2000 2000 1"), 1);
    r.link.send_state('S', false, 0, 0, 1, true);
    CHECK_EQ(r.count("H S 2000 2000 1"), 1);
}

TEST(link_packets_are_framed_and_parse_on_pico) {
    LinkRig r;
    r.link.send_state('C', true, -0.0904, 0.0904, 7);
    size_t at = r.wire.written.find("\nH C");
    CHECK(at != std::string::npos);
    std::string line = r.wire.written.substr(at + 1, r.wire.written.find('\n', at + 1) - at - 1);
    std::vector<char> buf(line.begin(), line.end());
    buf.push_back('\0');
    uint16_t seq;
    proto::HostState st{};
    CHECK(proto::decode_state(buf.data(), &st, &seq));
    CHECK(st.code == 'C' && st.face && st.x == -90 && st.y == 90 && st.count == 7u);
}

TEST(link_open_failure_retries) {
    LinkRig* r = new LinkRig();  // constructor already opened once
    r->link.close();
    r->wire.gone = true;
    r->t += 10;
    r->link.poll();
    CHECK(r->link.status() == PicoLink::Status::Offline);
    r->link.send_state('A', true, 0, 0, 0);
    r->wire.gone = false;
    r->link.send_state('A', true, 0, 0, 0);  // before the retry interval: still offline
    CHECK(r->link.status() == PicoLink::Status::Offline);
    r->t += PicoLink::kReconnectInterval + 0.1;
    r->link.send_state('A', true, 0.5, 0, 0);
    CHECK_EQ(r->wire.opens, 2);
    CHECK(r->count("H A 500 0 0") == 1);
    delete r;
}

TEST(link_write_error_reconnects_and_would_block_drops) {
    LinkRig r;
    r.t += 0.1;
    r.wire.would_block = true;
    r.link.send_state('A', true, 0.2, 0, 0);
    CHECK_EQ(r.link.stats().dropped, 1L);
    CHECK(r.link.status() != PicoLink::Status::Offline);
    r.t += 0.1;
    r.wire.fail_write = true;
    r.link.send_state('A', true, 0.2, 0, 0);
    CHECK(r.link.status() == PicoLink::Status::Offline);
    r.t += PicoLink::kReconnectInterval + 0.1;
    r.link.poll();
    CHECK_EQ(r.wire.opens, 2);
    CHECK_EQ(r.link.stats().reconnects, 1L);
}

TEST(link_pong_partial_and_timeout) {
    LinkRig r;
    CHECK(r.link.status() == PicoLink::Status::NoReply);
    std::string pong = "\nPONG fw=3.0.0 proto=2 state=IDLE*";
    char cs[4];
    std::snprintf(cs, sizeof cs, "%02X", proto::checksum(pong.c_str() + 1, pong.size() - 2));
    pong += std::string(cs) + "\n";
    r.wire.incoming = pong.substr(0, 10);
    r.link.poll();
    CHECK(r.link.status() == PicoLink::Status::NoReply);
    r.t += 0.01;
    r.wire.incoming = pong.substr(10);
    r.link.poll();
    CHECK(r.link.status() == PicoLink::Status::Ok);
    CHECK_EQ(r.link.firmware(), std::string("3.0.0"));
    CHECK_EQ(r.link.describe(), std::string("OK IDLE"));
    r.t += PicoLink::kReplyTimeout + 1;
    CHECK(r.link.status() == PicoLink::Status::NoReply);
    r.wire.incoming = "\xff\xfe\nPONG fw=1*00\n";
    r.link.poll();
    CHECK_EQ(r.link.stats().rx_bad, 1L);
}

TEST(link_read_error_reconnects) {
    LinkRig r;
    r.wire.fail_read = true;
    r.link.poll();
    CHECK(r.link.status() == PicoLink::Status::Offline);
}

TEST(episode_gap_is_not_eye_closure_or_rearm) {
    DrowsinessDetector d;
    int count = 0;
    for (int i = 0; i <= 34; ++i) {
        auto a = i == 16 ? d.no_face(1.6) : d.update(.1, .1, i / 10.);
        count += d.new_episode();
        if (i == 16) CHECK(!a.drowsy());
        if (i == 17) CHECK(a.drowsy());
    }
    CHECK_EQ(count, 1);
    for (int i = 35; i <= 41; ++i) d.update(.31, .31, i / 10.);
    for (int i = 42; i <= 57; ++i) d.update(.1, .1, i / 10.);
    CHECK(d.new_episode());
}

TEST(gap_subtracted_hysteresis_and_timeout) {
    DrowsinessDetector d;
    d.update(.1, .1, 0);
    d.update(.21, .21, .1);
    d.no_face(.2);
    CHECK_NEAR(d.update(.21, .21, .3).closed_duration, .1, 1e-6);
    CHECK(d.update(.24, .24, .4).status == Status::Awake);
    d.update(.1, .1, .5);
    d.no_face(.6);
    CHECK_EQ(d.update(.1, .1, .9).closed_duration, 0.);
}

TEST(open_eye_median_calibration) {
    EarCalibration cal;
    CHECK(!cal.add(NAN, .3));
    CHECK(!cal.add(.04, .3));
    for (int i = 0; i < 39; ++i) CHECK(!cal.add(.30, .32));
    CHECK_NEAR(cal.add(.4, .4).value_or(-1), .21, 1e-6);
}
