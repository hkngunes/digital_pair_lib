# library/soc/f28388d/cpu1 - TMS320F28388D CPU1 subsystem (plan step M1): memory map,
# peripheral frames, F2838x clock tree (IMULT/REFDIV/ODIV PLL), DCC0-2, boot pins. The shared
# C2000 layer (CPU bus, flash folder, boot ROM frame, time loop, PIE, CPU timers, SCI,
# watchdog, GPIO, image loader) is library/soc/c2000_common.
cmake_minimum_required(VERSION 3.16)
project(dt_f28388d_cpu1 CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(NOT TARGET dt_c2000_common)
  add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../c2000_common ${CMAKE_BINARY_DIR}/c2000_common)
endif()
if(NOT TARGET dt_f28388d_shared)
  add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../shared ${CMAKE_BINARY_DIR}/f28388d_shared)
endif()
if(NOT TARGET dt_f28388d_emif)
  add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../emif ${CMAKE_BINARY_DIR}/f28388d_emif)
endif()

add_library(dt_f28388d_cpu1 src/clocks.cpp src/dcc.cpp src/cpu1.cpp)
target_include_directories(dt_f28388d_cpu1 PUBLIC include)
target_link_libraries(dt_f28388d_cpu1 PUBLIC dt_f28388d_shared dt_f28388d_emif)
target_compile_options(dt_f28388d_cpu1 PRIVATE -Wall -Wextra -Wno-unused-parameter)

add_executable(f28388d_cpu1_run tools/f28388d_cpu1_run.cpp)
target_link_libraries(f28388d_cpu1_run dt_f28388d_cpu1)

enable_testing()
add_executable(test_f28388d_cpu1 tests/test_cpu1.cpp)
target_link_libraries(test_f28388d_cpu1 dt_f28388d_cpu1)
add_test(NAME f28388d_cpu1 COMMAND test_f28388d_cpu1 WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/tests)
