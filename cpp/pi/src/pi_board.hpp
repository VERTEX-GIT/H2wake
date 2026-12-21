#pragma once

#include <cstdint>
#include <istream>
#include <optional>

namespace h2wake {

bool is_pi4_8gb_revision(uint32_t revision);
std::optional<uint32_t> read_device_tree_revision(std::istream& input);
std::optional<uint32_t> read_cpuinfo_revision(std::istream& input);
std::optional<uint32_t> installed_pi_revision();

}  // namespace h2wake
