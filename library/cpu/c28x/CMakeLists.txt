# library/cpu/c28x - TMS320C28x (+FPU32, +FPU64) instruction set simulator.
cmake_minimum_required(VERSION 3.16)
project(dt_c28x CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(NOT TARGET dt_common)   # a parent (library/sim) may have it already
  add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../common ${CMAKE_BINARY_DIR}/dt_common)
endif()

# Core model: plain C++ (no SystemC). Only dt/obs/event.hpp from library/common is used.
add_library(dt_c28x_core src/core.cpp src/decode.cpp src/exec.cpp src/fpu.cpp)
target_include_directories(dt_c28x_core PUBLIC include ${CMAKE_CURRENT_LIST_DIR}/../../common/include
                                        PRIVATE src)
target_compile_options(dt_c28x_core PRIVATE -Wall -Wextra -Wno-unused-parameter)
set_source_files_properties(src/fpu.cpp PROPERTIES COMPILE_OPTIONS "-frounding-math;-fno-fast-math;-ffp-contract=off")

enable_testing()
add_executable(test_c28x_core tests/test_core.cpp)
target_include_directories(test_c28x_core PRIVATE tests src)
target_link_libraries(test_c28x_core dt_c28x_core)
add_test(NAME c28x_core COMMAND test_c28x_core WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/tests)
add_executable(test_c28x_fpu64 tests/test_fpu64.cpp)
target_include_directories(test_c28x_fpu64 PRIVATE tests src)
target_link_libraries(test_c28x_fpu64 dt_c28x_core)
set_source_files_properties(tests/test_fpu64.cpp PROPERTIES COMPILE_OPTIONS "-frounding-math;-fno-fast-math;-ffp-contract=off")
add_test(NAME c28x_fpu64 COMMAND test_c28x_fpu64 WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/tests)

add_executable(c28x_dis tools/c28x_dis.cpp)
# tools/asm28.py: table-driven encoder used to build the test programs (tests/*.inc)
target_link_libraries(c28x_dis dt_c28x_core)

if(SYSTEMC_LIBRARY AND SYSTEMC_INCLUDE_DIR)
  add_library(dt_c28x_sc src/c28x_sc.cpp)
  target_link_libraries(dt_c28x_sc PUBLIC dt_c28x_core dt_common)
  add_executable(test_c28x_sc tests/test_sc.cpp)
  target_include_directories(test_c28x_sc PRIVATE tests)
  target_link_libraries(test_c28x_sc dt_c28x_sc)
  add_test(NAME c28x_sc COMMAND test_c28x_sc WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/tests)
else()
  message(STATUS "SystemC not found: building only the core model and its tests")
endif()
