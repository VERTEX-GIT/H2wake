# H2WAKE Pico firmware (C++; Pico H RP2040 or Pico 2 RP2350) -> h2wake_pico.uf2
#
#   export PICO_SDK_PATH=/path/to/pico-sdk        # SDK 2.3.1
#   cmake -S cpp/pico -B build-pico -G Ninja -DPICO_BOARD=pico    # or pico2
#   cmake --build build-pico                      # -> build-pico/h2wake_pico.uf2
#
# Hold BOOTSEL while plugging in the Pico (or send "bootsel"), then copy the
# .uf2 to the BOOTSEL drive.  See docs/DEPLOYMENT_GUIDE.md.
cmake_minimum_required(VERSION 3.13)

if(NOT DEFINED PICO_BOARD)
  set(PICO_BOARD pico CACHE STRING "Board type: pico (RP2040) or pico2 (RP2350)")
endif()

include(pico_sdk_import.cmake)

project(h2wake_pico C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_executable(h2wake_pico
  src/main.cpp
  src/core.cpp
  src/oled.cpp
)

target_include_directories(h2wake_pico PRIVATE
  ${CMAKE_CURRENT_LIST_DIR}/src
  ${CMAKE_CURRENT_LIST_DIR}/../common
)

option(H2WAKE_OLED_FACE "OLED shows the face image (src/OLED_128x64.h) instead of the status" OFF)
target_compile_definitions(h2wake_pico PRIVATE
  H2WAKE_PICO_DEVICE=1
  $<$<BOOL:${H2WAKE_OLED_FACE}>:H2WAKE_OLED_FACE_ON=1>
  # Never block core0 long on a USB host that does not read.
  PICO_STDIO_USB_STDOUT_TIMEOUT_US=20000
  # Flash writes park core1 via multicore lockout (core1 calls
  # multicore_lockout_victim_init()).
  PICO_FLASH_SAFE_EXECUTE_SUPPORT_MULTICORE_LOCKOUT=1
)

# Only our own sources get the strict warning set (SDK sources are not ours).
set_source_files_properties(src/main.cpp src/core.cpp src/oled.cpp PROPERTIES
  COMPILE_OPTIONS "-Wall;-Wextra")

target_link_libraries(h2wake_pico
  pico_stdlib
  pico_multicore
  pico_flash
  pico_bootrom
  hardware_pwm
  hardware_i2c
  hardware_uart
  hardware_watchdog
  hardware_flash
  hardware_clocks
)

pico_enable_stdio_usb(h2wake_pico 1)
pico_enable_stdio_uart(h2wake_pico 0)

pico_set_program_name(h2wake_pico "H2WAKE Pico firmware")
pico_set_program_version(h2wake_pico "4.0.0")

pico_add_extra_outputs(h2wake_pico)
