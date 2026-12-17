# Pico firmware host tests, included by cpp/CMakeLists.txt.
# The portable firmware core (cpp/pico/src/core.cpp) is compiled for the host
# and driven through a fake RP2040 (cpp/pico/test_support/fake_hal.hpp).
# Needs include dirs: cpp/pico/src and cpp/common.
set(H2WAKE_PICO_TEST_SOURCES
  ${CMAKE_CURRENT_LIST_DIR}/test_pico_core.cpp
  ${CMAKE_CURRENT_LIST_DIR}/test_pico_firmware.cpp
  ${CMAKE_CURRENT_LIST_DIR}/test_link_integration.cpp
  ${CMAKE_CURRENT_LIST_DIR}/../pico/src/core.cpp
  ${CMAKE_CURRENT_LIST_DIR}/../pico/src/oled.cpp
)
