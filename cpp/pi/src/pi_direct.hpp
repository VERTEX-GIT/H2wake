#pragma once

#include <memory>

#include "pico_out.hpp"

namespace h2wake {
std::unique_ptr<PicoOut> make_pi_direct();
}
