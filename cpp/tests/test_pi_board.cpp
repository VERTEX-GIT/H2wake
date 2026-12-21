#include "check.hpp"
#include "pi_board.hpp"

#include <sstream>

using namespace h2wake;

TEST(pi4_8gb_revision_accepts_the_board_and_memory_fields) {
    CHECK(is_pi4_8gb_revision(0xd03114));
    CHECK(is_pi4_8gb_revision(0xd03115));
    CHECK(is_pi4_8gb_revision(0x80d03114));
    CHECK(!is_pi4_8gb_revision(0xb03114));  // 4B 2 GB
    CHECK(!is_pi4_8gb_revision(0xc03114));  // 4B 4 GB
    CHECK(!is_pi4_8gb_revision(0xd04170));  // Pi 5 8 GB
    CHECK(!is_pi4_8gb_revision(0xd03140));  // CM4 8 GB
    CHECK(!is_pi4_8gb_revision(0x503114)); // no new-style flag
    CHECK(!is_pi4_8gb_revision(0));
}

TEST(pi4_8gb_revision_decodes_linux_sources) {
    std::istringstream device_tree(std::string("\x00\xd0\x31\x14", 4));
    CHECK_EQ(read_device_tree_revision(device_tree).value_or(0), 0xd03114u);
    std::istringstream short_tree("abc");
    CHECK(!read_device_tree_revision(short_tree));
    std::istringstream cpuinfo("Hardware : BCM2711\nRevision\t: d03114  \n");
    CHECK_EQ(read_cpuinfo_revision(cpuinfo).value_or(0), 0xd03114u);
    std::istringstream malformed("Revision : d03114x\n");
    CHECK(!read_cpuinfo_revision(malformed));
    std::istringstream missing("Model : Raspberry Pi 4 Model B\n");
    CHECK(!read_cpuinfo_revision(missing));
}
