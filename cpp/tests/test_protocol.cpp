// Shared UART protocol: framing, parsing, line reader, Python compatibility.
#include <cstring>
#include <random>
#include <string>

#include "check.hpp"
#include "protocol.hpp"

using namespace h2wake::proto;

static std::string framed(const char* payload) {
    char buf[128];
    frame(payload, buf, sizeof buf);
    return buf;
}

TEST(protocol_matches_python_bytes) {
    // Generated with uart_protocol.frame() from the Python implementation.
    CHECK_EQ(framed("T 120 -45"), std::string("\nT 120 -45*4B\n"));
    CHECK_EQ(framed("N"), std::string("\nN*4E\n"));
    CHECK_EQ(framed("P"), std::string("\nP*50\n"));
    CHECK_EQ(framed("PONG fw=2.0.0 proto=2 state=IDLE"), std::string("\nPONG fw=2.0.0 proto=2 state=IDLE*1F\n"));
    CHECK_EQ(framed("X fan 2"), std::string("\nX fan 2*03\n"));
    CHECK_EQ(framed("T -1000 1000"), std::string("\nT -1000 1000*79\n"));
}

TEST(protocol_target_payload_matches_python_rounding) {
    char b[32];
    target_payload(0.1234, -0.5678, b, sizeof b);
    CHECK_EQ(std::string(b), std::string("T 123 -568"));
    target_payload(-0.0904, 0.0904, b, sizeof b);
    CHECK_EQ(std::string(b), std::string("T -90 90"));
    target_payload(0.0005, -0.0005, b, sizeof b);
    CHECK_EQ(std::string(b), std::string("T 0 0"));
    target_payload(-0.0015, 0.0025, b, sizeof b);
    CHECK_EQ(std::string(b), std::string("T -2 2"));
    target_payload(5.0, -7.0, b, sizeof b);
    CHECK_EQ(std::string(b), std::string("T 1000 -1000"));
    target_payload(NAN, 0, b, sizeof b);
    CHECK_EQ(std::string(b), std::string("T 0 0"));
}

TEST(protocol_unframe) {
    char ok[] = "T 120 -45*4B";
    char* payload = unframe(ok);  // modifies the buffer in place
    CHECK(payload && std::strcmp(payload, "T 120 -45") == 0);
    char lower[] = "T 120 -45*4b";
    CHECK(unframe(lower) != nullptr);
    char bad[] = "T 120 -45*00";
    CHECK(unframe(bad) == nullptr);
    char none[] = "T 1 2";
    CHECK(unframe(none) == nullptr);
    char none2[] = "T 1 2";
    CHECK(unframe(none2, false) != nullptr);
    char shortcs[] = "T 1 2*1";
    CHECK(unframe(shortcs) == nullptr);
    char empty[] = "   ";
    CHECK(unframe(empty) == nullptr);
}

TEST(protocol_parse_target) {
    int x, y;
    CHECK(parse_target("T 0 0", &x, &y) && x == 0 && y == 0);
    CHECK(parse_target("T -1000 1000", &x, &y) && x == -1000 && y == 1000);
    CHECK(parse_target("T +5 -7", &x, &y) && x == 5 && y == -7);
    for (const char* bad : {"T 1001 0", "T 0 -1001", "T", "T 1", "T 1 2 3", "X 1 2", "T a 2", "T 1.5 2",
                            "T 1e3 0", "T 0x10 0", "T - 0", "T 99999999 0", "t 1 2", ""})
        CHECK(!parse_target(bad, &x, &y));
}

TEST(protocol_line_reader) {
    LineReader<48> r(50);
    std::string got;
    auto feed = [&](const char* s, uint32_t t) {
        std::string lines;
        for (const char* p = s; *p; ++p)
            if (const char* l = r.push(static_cast<uint8_t>(*p), t)) lines += std::string(l) + "|";
        return lines;
    };
    CHECK_EQ(feed("T 1", 0), std::string(""));
    CHECK_EQ(feed("0 2\r\nP\n", 10), std::string("T 10 2|P|"));
    CHECK_EQ(feed("T 1\xff" "0 2\nS\n", 20), std::string("S|"));   // noise drops the line
    CHECK_EQ(feed(std::string(100, 'X').append("\nN\n").c_str(), 30), std::string("N|"));  // overflow
    feed("T 900", 40);                                           // cut mid-line
    CHECK_EQ(feed("P\n", 200), std::string("P|"));                // stale fragment dropped
    CHECK(r.dropped() >= 3);
    feed("T 1\x01", 300);                                         // corrupt, then sender dies
    CHECK_EQ(feed("N\n", 400), std::string("N|"));               // next line is not lost
}

TEST(protocol_field) {
    char v[16];
    CHECK(field("PONG fw=3.0.0 proto=2 state=IDLE", "proto", v, sizeof v) && std::string(v) == "2");
    CHECK(field("PONG fw=3.0.0 proto=2 state=IDLE", "state", v, sizeof v) && std::string(v) == "IDLE");
    CHECK(!field("PONG xfw=1", "fw", v, sizeof v));
}

TEST(protocol_random_corruption_never_yields_wrong_target) {
    std::mt19937 rng(7);
    for (int i = 0; i < 5000; ++i) {
        int x = int(rng() % 2001) - 1000, y = int(rng() % 2001) - 1000;
        char payload[32], buf[64];
        std::snprintf(payload, sizeof payload, "T %d %d", x, y);
        size_t len = frame(payload, buf, sizeof buf);
        buf[1 + rng() % (len - 2)] = static_cast<char>(rng() % 256);
        LineReader<48> r;
        for (size_t k = 0; k < len; ++k) {
            const char* line = r.push(static_cast<uint8_t>(buf[k]), 0);
            if (!line) continue;
            char copy[64];
            std::snprintf(copy, sizeof copy, "%s", line);
            char* p = unframe(copy);
            int a, b;
            if (p && parse_target(p, &a, &b)) CHECK(a == x && b == y);
        }
    }
}

// ---- protocol 3 state packet ------------------------------------------------
TEST(protocol_state_parse) {
    HostState st;
    CHECK(parse_state("H D 120 -45 3", &st) && st.code == 'D' && st.face && st.x == 120 && st.y == -45 &&
          st.count == 3u);
    CHECK(parse_state("H N 2000 2000 0", &st) && st.code == 'N' && !st.face);
    CHECK(parse_state("H S 2000 2000 12", &st) && st.code == 'S' && st.count == 12u);
    for (const char* bad : {"H N 0 0 1", "H A 2000 2000 1", "H X 0 0 1", "H A 1001 0 1", "H A 0 0 -1",
                            "H A 0 0", "H A 0 0 1 2", "T 0 0", "H AA 0 0 1", "H A 0 0 1000000", ""})
        CHECK(!parse_state(bad, &st));
}

TEST(protocol_state_payload) {
    char b[48];
    state_payload('D', true, 0.1234, -0.5678, 2, b, sizeof b);
    CHECK_EQ(std::string(b), std::string("H D 123 -568 2"));
    state_payload('A', false, 0.5, 0.5, 2, b, sizeof b);
    CHECK_EQ(std::string(b), std::string("H N 2000 2000 2"));
    state_payload('S', false, 0, 0, 5, b, sizeof b);
    CHECK_EQ(std::string(b), std::string("H S 2000 2000 5"));
    for (char c : std::string("NIOCADS")) {
        state_payload(c, true, -2.0, 2.0, 1, b, sizeof b);
        HostState st;
        CHECK(parse_state(b, &st));
        CHECK_EQ(st.code, c);
    }
}

TEST(protocol_state_from_main_python_app) {
    // pico_tracking.py on main sends unframed "\nH <code> x y count\n".
    LineReader<256> r;
    std::string wire = "\nH C 120 -45 3\n";
    const char* got = nullptr;
    for (char c : wire)
        if (const char* l = r.push(static_cast<uint8_t>(c), 0)) got = l;
    CHECK(got != nullptr);
    char copy[64];
    std::snprintf(copy, sizeof copy, "%s", got);
    CHECK(unframe(copy) == nullptr);  // no checksum ...
    char* payload = unframe(copy, false);  // ... accepted as legacy
    HostState st;
    CHECK(payload && parse_state(payload, &st) && st.code == 'C' && st.count == 3u);
    CHECK_EQ(std::string(state_label('I')), std::string("CHECK EYES"));
    CHECK_EQ(std::string(state_label('O')), std::string("ONE EYE"));
}
