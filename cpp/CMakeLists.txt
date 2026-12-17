# H2WAKE C++ (Raspberry Pi 4B app + host tests).
# The Pico firmware is a separate project: cpp/pico (needs the Pico SDK).
cmake_minimum_required(VERSION 3.16)
project(h2wake_cpp LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(H2WAKE_BUILD_APP "Build the Pi app (needs OpenCV + ONNX Runtime)" ON)
option(H2WAKE_BUILD_TESTS "Build host tests" ON)
option(H2WAKE_WITH_LGPIO "Use lgpio for the fan heartbeat GPIO (Pi)" OFF)
set(ONNXRUNTIME_ROOT "" CACHE PATH "ONNX Runtime directory (include/, lib/)")

add_compile_options(-Wall -Wextra)
find_package(Threads REQUIRED)

# ---- hardware-free core (always) ------------------------------------------
add_library(h2wake_core STATIC
  pi/src/config.cpp
  pi/src/log.cpp
  pi/src/pico_link.cpp
  pi/src/serial_port.cpp
  pi/src/fan_signal.cpp
  pi/src/affinity.cpp
)
target_include_directories(h2wake_core PUBLIC common pi/src)
target_link_libraries(h2wake_core PUBLIC Threads::Threads)
if(H2WAKE_WITH_LGPIO)
  find_library(LGPIO_LIB lgpio REQUIRED)
  target_compile_definitions(h2wake_core PUBLIC H2WAKE_HAVE_LGPIO=1)
  target_link_libraries(h2wake_core PUBLIC ${LGPIO_LIB})
endif()

# ---- vision + app ------------------------------------------------------------
if(H2WAKE_BUILD_APP)
  find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs videoio highgui)
  if(NOT ONNXRUNTIME_ROOT)
    set(ONNXRUNTIME_ROOT ${CMAKE_SOURCE_DIR}/third_party/onnxruntime)
  endif()
  find_path(ORT_INCLUDE onnxruntime_cxx_api.h PATHS ${ONNXRUNTIME_ROOT}/include NO_DEFAULT_PATH REQUIRED)
  find_library(ORT_LIB onnxruntime PATHS ${ONNXRUNTIME_ROOT}/lib NO_DEFAULT_PATH REQUIRED)

  add_library(h2wake_vision STATIC
    pi/src/face_mesh.cpp
    pi/src/camera.cpp
    pi/src/inference.cpp
    pi/src/monitor.cpp
  )
  target_include_directories(h2wake_vision PUBLIC ${ORT_INCLUDE} ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(h2wake_vision PUBLIC h2wake_core ${OpenCV_LIBS} ${ORT_LIB})
  get_filename_component(ORT_LIBDIR ${ORT_LIB} DIRECTORY)

  add_executable(h2wake_bench tools/bench.cpp)
  target_link_libraries(h2wake_bench PRIVATE h2wake_vision)
  target_compile_definitions(h2wake_bench PRIVATE H2WAKE_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
  set_target_properties(h2wake_bench PROPERTIES BUILD_RPATH "${ORT_LIBDIR}" INSTALL_RPATH "${ORT_LIBDIR}")

  add_executable(h2wake pi/src/main.cpp)
  target_link_libraries(h2wake PRIVATE h2wake_vision)
  set_target_properties(h2wake PROPERTIES BUILD_RPATH "${ORT_LIBDIR}" INSTALL_RPATH "${ORT_LIBDIR}")
endif()

# ---- tests -------------------------------------------------------------------
if(H2WAKE_BUILD_TESTS)
  file(GLOB PI_TESTS tests/test_protocol.cpp tests/test_pi_*.cpp)
  if(NOT H2WAKE_BUILD_APP)
    list(FILTER PI_TESTS EXCLUDE REGEX "test_pi_(face|monitor|camera|inference)")
  endif()
  set(H2WAKE_PICO_TEST_SOURCES "")
  if(EXISTS ${CMAKE_SOURCE_DIR}/tests/pico_tests.cmake)
    include(${CMAKE_SOURCE_DIR}/tests/pico_tests.cmake)
  endif()
  add_executable(h2wake_tests tests/test_main.cpp ${PI_TESTS} ${H2WAKE_PICO_TEST_SOURCES})
  target_include_directories(h2wake_tests PRIVATE tests pico/src)
  target_compile_definitions(h2wake_tests PRIVATE H2WAKE_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
  if(H2WAKE_BUILD_APP)
    target_link_libraries(h2wake_tests PRIVATE h2wake_vision)
    set_target_properties(h2wake_tests PROPERTIES BUILD_RPATH "${ORT_LIBDIR}")
  else()
    target_link_libraries(h2wake_tests PRIVATE h2wake_core)
  endif()
  enable_testing()
  add_test(NAME h2wake_tests COMMAND h2wake_tests)
endif()
