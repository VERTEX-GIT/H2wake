#pragma once

#include <cstdint>

namespace h2wake {
class PicoOut {
public:
    virtual ~PicoOut() = default;
    virtual void send_state(char code, bool face, double x, double y, uint32_t count, bool force) = 0;
    virtual void poll() = 0;
};
}
