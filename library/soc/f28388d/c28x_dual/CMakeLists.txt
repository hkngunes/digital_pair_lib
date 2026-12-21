# library/soc/f28388d/c28x_dual - F28388D CPU1 + CPU2 on one time line (plan step M3): shared
# GS/message RAMs and IPC, CPU2 boot by CPU1 (Device_bootCPU2), adjustable sync slice.
cmake_minimum_required(VERSION 3.16)
project(dt_f28388d_c28x_dual CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(NOT TARGET dt_f28388d_cpu1)
  add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../cpu1 ${CMAKE_BINARY_DIR}/f28388d_cpu1)
endif()
if(NOT TARGET dt_f28388d_cpu2)
  add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../cpu2 ${CMAKE_BINARY_DIR}/f28388d_cpu2)
endif()

add_library(dt_f28388d_c28x_dual src/c28x_dual.cpp)
target_include_directories(dt_f28388d_c28x_dual PUBLIC include)
target_link_libraries(dt_f28388d_c28x_dual PUBLIC dt_f28388d_cpu1 dt_f28388d_cpu2)
target_compile_options(dt_f28388d_c28x_dual PRIVATE -Wall -Wextra -Wno-unused-parameter)

add_executable(f28388d_dual_run tools/f28388d_dual_run.cpp)
target_link_libraries(f28388d_dual_run dt_f28388d_c28x_dual)

enable_testing()
add_executable(test_f28388d_c28x_dual tests/test_dual.cpp)
target_link_libraries(test_f28388d_c28x_dual dt_f28388d_c28x_dual)
add_test(NAME f28388d_c28x_dual COMMAND test_f28388d_c28x_dual WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/tests)
