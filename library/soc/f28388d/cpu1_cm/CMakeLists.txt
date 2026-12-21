# library/soc/f28388d/cpu1_cm - F28388D CPU1 + CM on one time line (plan step M4): CPU1 boots
# the CM (Device_bootCM), CPU1<->CM IPC and message RAMs, the CM's UART0. Runner f28388d_cm_run.
cmake_minimum_required(VERSION 3.16)
project(dt_f28388d_cpu1_cm CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(NOT TARGET dt_f28388d_cpu1)
  add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../cpu1 ${CMAKE_BINARY_DIR}/f28388d_cpu1)
endif()
if(NOT TARGET dt_f28388d_cm)
  add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../cm ${CMAKE_BINARY_DIR}/f28388d_cm)
endif()

add_library(dt_f28388d_cpu1_cm src/cpu1_cm.cpp)
target_include_directories(dt_f28388d_cpu1_cm PUBLIC include)
target_link_libraries(dt_f28388d_cpu1_cm PUBLIC dt_f28388d_cpu1 dt_f28388d_cm)
target_compile_options(dt_f28388d_cpu1_cm PRIVATE -Wall -Wextra -Wno-unused-parameter)

add_executable(f28388d_cm_run tools/f28388d_cm_run.cpp)
target_link_libraries(f28388d_cm_run dt_f28388d_cpu1_cm)

enable_testing()
add_executable(test_f28388d_cpu1_cm tests/test_cpu1_cm.cpp)
target_link_libraries(test_f28388d_cpu1_cm dt_f28388d_cpu1_cm)
add_test(NAME f28388d_cpu1_cm COMMAND test_f28388d_cpu1_cm WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/tests)
