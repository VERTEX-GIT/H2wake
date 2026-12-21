#include "pi_board.hpp"

#include <array>
#include <charconv>
#include <fstream>
#include <string>
#include <string_view>

namespace h2wake {

bool is_pi4_8gb_revision(uint32_t revision) {
    // Raspberry Pi new-style board revision fields.
    constexpr uint32_t new_style = 1u << 23;
    constexpr uint32_t pi4_model_b = 0x11;
    constexpr uint32_t eight_gib = 5;
    return (revision & new_style) && ((revision >> 4) & 0xffu) == pi4_model_b &&
           ((revision >> 20) & 7u) == eight_gib;
}

std::optional<uint32_t> read_device_tree_revision(std::istream& input) {
    std::array<unsigned char, 4> bytes{};
    if (!input.read(reinterpret_cast<char*>(bytes.data()), bytes.size())) return std::nullopt;
    uint32_t value = 0;
    for (unsigned char byte : bytes) value = (value << 8) | byte;
    return value;
}

std::optional<uint32_t> read_cpuinfo_revision(std::istream& input) {
    for (std::string line; std::getline(input, line);) {
        auto colon = line.find(':');
        if (colon == std::string::npos || colon == 0) continue;
        auto key_end = line.find_last_not_of(" \t", colon - 1);
        if (key_end == std::string::npos || line.compare(0, key_end + 1, "Revision") != 0) continue;
        auto start = line.find_first_not_of(" \t\r", colon + 1);
        if (start == std::string::npos) return std::nullopt;
        auto end = line.find_last_not_of(" \t\r");
        auto text = std::string_view(line).substr(start, end - start + 1);
        uint32_t value = 0;
        const auto parsed = std::from_chars(text.data(), text.data() + text.size(), value, 16);
        if (parsed.ec == std::errc{} && parsed.ptr == text.data() + text.size()) return value;
        return std::nullopt;
    }
    return std::nullopt;
}

std::optional<uint32_t> installed_pi_revision() {
#if defined(__linux__)
    std::ifstream tree("/proc/device-tree/system/linux,revision", std::ios::binary);
    if (auto revision = read_device_tree_revision(tree)) return revision;
    std::ifstream cpuinfo("/proc/cpuinfo");
    return read_cpuinfo_revision(cpuinfo);
#else
    return std::nullopt;
#endif
}

}  // namespace h2wake
