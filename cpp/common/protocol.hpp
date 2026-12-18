// H2WAKE UART line protocol, shared by the Pico firmware and the Pi app.
//
// Protocol 4: H code x y count seq*CCCC, CRC-16/CCITT-FALSE.
// P/S queries, console commands and replies retain the diagnostic XOR format.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace h2wake::proto {

constexpr int kVersion = 4;
constexpr int kNoFace = 2000;
constexpr uint32_t kMaxCount = 999999;  // parse_int takes up to 6 digits
constexpr int kTargetMax = 1000;

inline uint8_t checksum(const char* payload, size_t len) {
    uint8_t value = 0;
    for (size_t i = 0; i < len; ++i) value ^= static_cast<uint8_t>(payload[i]);
    return value;
}

// Writes "\n<payload>*XX\n" into out (leading newline resynchronises the
// receiver after a cut line).  Returns bytes written, 0 if it does not fit.
inline size_t frame(const char* payload, char* out, size_t cap, bool leading_newline = true) {
    size_t len = std::strlen(payload);
    size_t need = len + 4 + (leading_newline ? 1 : 0);
    if (need + 1 > cap) return 0;
    size_t pos = 0;
    if (leading_newline) out[pos++] = '\n';
    std::memcpy(out + pos, payload, len);
    pos += len;
    static const char hex[] = "0123456789ABCDEF";
    uint8_t c = checksum(payload, len);
    out[pos++] = '*';
    out[pos++] = hex[c >> 4];
    out[pos++] = hex[c & 0xF];
    out[pos++] = '\n';
    out[pos] = '\0';
    return pos;
}

inline int hex_value(char ch) {
    if (ch >= '0' && ch <= '9') return ch - '0';
    if (ch >= 'A' && ch <= 'F') return ch - 'A' + 10;
    if (ch >= 'a' && ch <= 'f') return ch - 'a' + 10;
    return -1;
}

// Validates a received line in place.  On success the payload is
// NUL-terminated inside `line` and returned; otherwise nullptr.
inline char* unframe(char* line, bool require_checksum = true) {
    // trim
    while (*line == ' ' || *line == '\t') ++line;
    size_t len = std::strlen(line);
    while (len && (line[len - 1] == ' ' || line[len - 1] == '\t')) line[--len] = '\0';
    if (!len) return nullptr;
    char* star = std::strrchr(line, '*');
    if (!star) return require_checksum ? nullptr : line;
    size_t plen = static_cast<size_t>(star - line);
    if (len - plen != 3) return nullptr;
    int hi = hex_value(star[1]), lo = hex_value(star[2]);
    if (hi < 0 || lo < 0) return nullptr;
    if (static_cast<uint8_t>(hi * 16 + lo) != checksum(line, plen)) return nullptr;
    *star = '\0';
    return line;
}

// Strict decimal integer: optional sign, 1..6 digits, nothing else.
inline bool parse_int(const char* text, size_t len, int* out) {
    if (!len) return false;
    size_t i = 0;
    bool neg = false;
    if (text[0] == '+' || text[0] == '-') {
        neg = text[0] == '-';
        i = 1;
    }
    size_t digits = len - i;
    if (digits == 0 || digits > 6) return false;
    int value = 0;
    for (; i < len; ++i) {
        if (text[i] < '0' || text[i] > '9') return false;
        value = value * 10 + (text[i] - '0');
    }
    *out = neg ? -value : value;
    return true;
}

// Splits on spaces into at most max_words; returns the count, or -1 if
// there are more words than max_words.
inline int split(const char* text, const char** starts, size_t* lens, int max_words) {
    int count = 0;
    const char* p = text;
    while (*p) {
        while (*p == ' ') ++p;
        if (!*p) break;
        if (count == max_words) return -1;
        starts[count] = p;
        while (*p && *p != ' ') ++p;
        lens[count] = static_cast<size_t>(p - starts[count]);
        ++count;
    }
    return count;
}

// "T x y" -> true with x/y in -1000..1000.
inline bool parse_target(const char* payload, int* x, int* y) {
    const char* w[4];
    size_t l[4];
    if (split(payload, w, l, 3) != 3) return false;
    if (l[0] != 1 || w[0][0] != 'T') return false;
    int a, b;
    if (!parse_int(w[1], l[1], &a) || !parse_int(w[2], l[2], &b)) return false;
    if (a < -kTargetMax || a > kTargetMax || b < -kTargetMax || b > kTargetMax) return false;
    *x = a;
    *y = b;
    return true;
}

// Writes "T x y" for offsets in -1..1 (clamped; rounded half to even like
// Python's round(), so both Pi implementations send identical packets).
inline void target_payload(double x_error, double y_error, char* out, size_t cap) {
    auto conv = [](double v) {
        if (!(v == v)) v = 0;  // NaN -> 0
        v = v < -1 ? -1 : v > 1 ? 1 : v;
        return static_cast<int>(std::nearbyint(v * kTargetMax));
    };
    std::snprintf(out, cap, "T %d %d", conv(x_error), conv(y_error));
}

// Byte stream -> complete printable lines.  Lines with non-printable bytes,
// overlong lines and lines left unfinished longer than partial_timeout_ms
// are dropped.
template <size_t MaxLen>
class LineReader {
public:
    explicit LineReader(uint32_t partial_timeout_ms = 50) : timeout_ms_(partial_timeout_ms) {}

    // Feeds one byte; returns a NUL-terminated line when one completes.
    // The pointer stays valid until the next call.
    const char* push(uint8_t byte, uint32_t now_ms) {
        // A stale fragment (or a stale corrupt line) is dropped: the sender died mid-line.
        if ((len_ || corrupt_) && has_last_ &&
            static_cast<int32_t>(now_ms - last_ms_) > static_cast<int32_t>(timeout_ms_)) {
            len_ = 0;
            corrupt_ = false;
            ++dropped_;
        }
        last_ms_ = now_ms;
        has_last_ = true;
        if (byte == '\n' || byte == '\r') {
            const char* result = nullptr;
            if (corrupt_) {
                ++dropped_;
            } else if (len_) {
                buf_[len_] = '\0';
                std::memcpy(out_, buf_, len_ + 1);
                result = out_;
            }
            len_ = 0;
            corrupt_ = false;
            return result;
        }
        if (corrupt_) return nullptr;
        if (byte < 32 || byte > 126 || len_ >= MaxLen) {
            corrupt_ = true;
            len_ = 0;
            return nullptr;
        }
        buf_[len_++] = static_cast<char>(byte);
        return nullptr;
    }

    void reset() {
        len_ = 0;
        corrupt_ = false;
    }
    uint32_t dropped() const { return dropped_; }

private:
    char buf_[MaxLen + 1] = {};
    char out_[MaxLen + 1] = {};
    size_t len_ = 0;
    bool corrupt_ = false;
    bool has_last_ = false;
    uint32_t last_ms_ = 0;
    uint32_t timeout_ms_;
    uint32_t dropped_ = 0;
};

// ---- protocol 3 state packet ---------------------------------------------
struct HostState {
    char code = 'N';     // N I O C A D S
    bool face = false;
    int x = 0, y = 0;    // valid when face
    uint32_t count = 0;
};

inline bool valid_state_code(char c) { return c && std::strchr("NIOCADS", c) != nullptr; }

// OLED / log label for a state code (same words as pico/main.py on main).
inline const char* state_label(char code) {
    switch (code) {
        case 'N': return "NO FACE";
        case 'I': return "CHECK EYES";
        case 'O': return "ONE EYE";
        case 'C': return "EYES CLOSED";
        case 'A': return "AWAKE";
        case 'D': return "DROWSY";
        case 'S': return "STOPPED";
        default: return "?";
    }
}

// Parses "H <code> <x> <y> <count>"; rejects anything out of range.
inline bool parse_state(const char* payload, HostState* out) {
    const char* w[6];
    size_t l[6];
    if (split(payload, w, l, 6) != 5) return false;
    if (l[0] != 1 || w[0][0] != 'H' || l[1] != 1 || !valid_state_code(w[1][0])) return false;
    int x, y, count;
    if (!parse_int(w[2], l[2], &x) || !parse_int(w[3], l[3], &y) || !parse_int(w[4], l[4], &count)) return false;
    if (count < 0 || static_cast<uint32_t>(count) > kMaxCount) return false;
    HostState st;
    st.code = w[1][0];
    st.count = static_cast<uint32_t>(count);
    if (st.code == 'N' || st.code == 'S') {
        if (x != kNoFace || y != kNoFace) return false;
    } else {
        if (x < -kTargetMax || x > kTargetMax || y < -kTargetMax || y > kTargetMax) return false;
        st.face = true;
        st.x = x;
        st.y = y;
    }
    *out = st;
    return true;
}

// Builds the state payload. Without a face the code becomes N (or stays S)
// and the position is sent as 2000 2000.
inline uint16_t crc16(const char* data, size_t n) {
    uint16_t crc = 0xffff;
    for (size_t i = 0; i < n; ++i) {
        crc ^= uint16_t(uint8_t(data[i])) << 8;
        for (int j = 0; j < 8; ++j)
            crc = uint16_t((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
    }
    return crc;
}

inline size_t state_frame(const char* payload, uint16_t seq, char* out, size_t cap) {
    int n = std::snprintf(out, cap, "\n%s %u", payload, unsigned(seq));
    if (n < 1 || size_t(n) + 7 > cap) return 0;
    unsigned crc = crc16(out + 1, n - 1);
    std::snprintf(out + n, 7, "*%04X\n", crc);
    return size_t(n) + 6;
}

// Destructive parse of one complete line, without LF.
inline bool decode_state(char* line, HostState* state, uint16_t* seq) {
    char* star = std::strchr(line, '*');
    if (!star || std::strlen(star + 1) != 4) return false;
    unsigned crc = 0;
    for (int i = 1; i <= 4; ++i) {
        int digit = hex_value(star[i]);
        if (digit < 0) return false;
        crc = crc * 16 + digit;
    }
    if (crc != crc16(line, star - line)) return false;
    *star = 0;
    char* split_at = std::strrchr(line, ' ');
    int id;
    if (!split_at || split_at[1] < '0' || split_at[1] > '9' ||
        !parse_int(split_at + 1, star - split_at - 1, &id) || id > 65535) return false;
    *split_at = 0;
    *seq = uint16_t(id);
    return parse_state(line, state);
}

inline void state_payload(char code, bool face, double x_error, double y_error, uint32_t count,
                          char* out, size_t cap) {
    if (count > kMaxCount) count = kMaxCount;
    if (code == 'N' || code == 'S' || !face) {
        if (code != 'S') code = 'N';
        std::snprintf(out, cap, "H %c %d %d %lu", code, kNoFace, kNoFace, static_cast<unsigned long>(count));
        return;
    }
    auto conv = [](double v) {
        if (!(v == v)) v = 0;
        v = v < -1 ? -1 : v > 1 ? 1 : v;
        return static_cast<int>(std::nearbyint(v * kTargetMax));
    };
    std::snprintf(out, cap, "H %c %d %d %lu", code, conv(x_error), conv(y_error), static_cast<unsigned long>(count));
}

// Finds "key=value" in a reply such as "PONG fw=3.0.0 proto=2 state=IDLE".
inline bool field(const char* payload, const char* key, char* out, size_t cap) {
    size_t klen = std::strlen(key);
    const char* p = payload;
    while ((p = std::strstr(p, key)) != nullptr) {
        bool at_word = p == payload || p[-1] == ' ';
        if (at_word && p[klen] == '=') {
            const char* v = p + klen + 1;
            size_t n = 0;
            while (v[n] && v[n] != ' ' && n + 1 < cap) {
                out[n] = v[n];
                ++n;
            }
            out[n] = '\0';
            return true;
        }
        p += klen;
    }
    return false;
}

}  // namespace h2wake::proto
