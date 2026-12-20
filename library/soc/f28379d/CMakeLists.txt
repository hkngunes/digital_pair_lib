# library/soc/f28379d - TMS320F28379D (CPU1 subsystem): memory map, peripheral frames,
# clocks, boot pins. The shared C2000 layer (CPU bus, flash folder, boot ROM frame, time
# loop, PIE, CPU timers, SCI, watchdog, GPIO, image loader) is library/soc/c2000_common.
cmake_minimum_required(VERSION 3.16)
project(dt_f28379d CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(NOT TARGET dt_c2000_common)
  add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../c2000_common ${CMAKE_BINARY_DIR}/c2000_common)
endif()

add_library(dt_f28379d src/peripherals.cpp src/device.cpp)
target_include_directories(dt_f28379d PUBLIC include)
target_link_libraries(dt_f28379d PUBLIC dt_c2000_common)
target_compile_options(dt_f28379d PRIVATE -Wall -Wextra -Wno-unused-parameter)

add_executable(f28379d_run tools/f28379d_run.cpp)
target_link_libraries(f28379d_run dt_f28379d)

enable_testing()
add_executable(test_f28379d tests/test_device.cpp)
target_link_libraries(test_f28379d dt_f28379d)
add_test(NAME f28379d COMMAND test_f28379d WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/tests)

if(SYSTEMC_LIBRARY AND SYSTEMC_INCLUDE_DIR AND TARGET dt_common)
  add_library(dt_f28379d_sc src/f28379d_sc.cpp)
  # SerialFrame (character-level UART/SCI protocol) is shared with the TM4C UART model,
  # header only; see library/common/PROPOSALS_c28x.md (move to common).
  target_include_directories(dt_f28379d_sc PUBLIC ${CMAKE_CURRENT_LIST_DIR}/../tm4c123/uart/include)
  target_link_libraries(dt_f28379d_sc PUBLIC dt_f28379d dt_common)
  add_executable(test_f28379d_sc tests/test_sc.cpp)
  target_link_libraries(test_f28379d_sc dt_f28379d_sc)
  add_test(NAME f28379d_sc COMMAND test_f28379d_sc WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/tests)
endif()
