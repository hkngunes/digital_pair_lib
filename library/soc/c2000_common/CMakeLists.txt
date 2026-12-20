# library/soc/c2000_common - shared C2000 (C28x) device layer: CPU bus, frame table, flash
# folder, boot ROM frame, time loop (DeviceBase), PIE, CPU timers, SCI, watchdog, GPIO,
# image loader (TI ELF/COFF, hex2000). Used by soc/f28379d (and later soc/f28388d).
cmake_minimum_required(VERSION 3.16)
project(dt_c2000_common CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(NOT TARGET dt_c28x_core)
  add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../cpu/c28x ${CMAKE_BINARY_DIR}/c28x)
endif()

add_library(dt_c2000_common src/peripherals.cpp src/gpio.cpp src/loader.cpp src/device_base.cpp)
target_include_directories(dt_c2000_common PUBLIC include)
target_link_libraries(dt_c2000_common PUBLIC dt_c28x_core)
target_compile_options(dt_c2000_common PRIVATE -Wall -Wextra -Wno-unused-parameter)

enable_testing()
add_executable(test_c2000_common tests/test_common.cpp)
target_link_libraries(test_c2000_common dt_c2000_common)
add_test(NAME c2000_common COMMAND test_c2000_common)
