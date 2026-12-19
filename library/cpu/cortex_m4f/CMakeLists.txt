# library/cpu/cortex_m4f - Cortex-M4F (ARMv7E-M + FPv4-SP) instruction set simulator.
cmake_minimum_required(VERSION 3.16)
project(dt_cortex_m4f CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../common ${CMAKE_BINARY_DIR}/dt_common)

# Core model: plain C++ (no SystemC). Only event.hpp from library/common is used.
add_library(dt_cortex_m4f_core
  src/core.cpp src/thumb16.cpp src/thumb32.cpp src/exceptions.cpp src/scs.cpp src/fpu.cpp src/semihost.cpp)
target_include_directories(dt_cortex_m4f_core PUBLIC include ${CMAKE_CURRENT_LIST_DIR}/../../common/include)
target_compile_options(dt_cortex_m4f_core PRIVATE -Wall -Wextra -Wno-unused-parameter)
# IEEE behaviour for the FPU model: honour the dynamic rounding mode, no fast-math.
set_source_files_properties(src/fpu.cpp PROPERTIES COMPILE_OPTIONS "-frounding-math;-fno-fast-math;-ffp-contract=off")

enable_testing()
add_executable(test_cortex_m4f_core tests/test_core.cpp)
target_include_directories(test_cortex_m4f_core PRIVATE tests)
target_link_libraries(test_cortex_m4f_core dt_cortex_m4f_core)
add_test(NAME cortex_m4f_core COMMAND test_cortex_m4f_core WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/tests)

# Command-line runner (flat memory + ELF loader + semihosting), used by the
# differential test against QEMU and for quick experiments.
add_executable(m4f_run tools/m4f_run.cpp)
target_include_directories(m4f_run PRIVATE tests)
target_link_libraries(m4f_run dt_cortex_m4f_core)

if(SYSTEMC_LIBRARY AND SYSTEMC_INCLUDE_DIR)
  add_library(dt_cortex_m4f_sc src/cortex_m4f_sc.cpp)
  target_link_libraries(dt_cortex_m4f_sc PUBLIC dt_cortex_m4f_core dt_common)
  add_executable(test_cortex_m4f_sc tests/test_sc.cpp)
  target_include_directories(test_cortex_m4f_sc PRIVATE tests)
  target_link_libraries(test_cortex_m4f_sc dt_cortex_m4f_sc)
  add_test(NAME cortex_m4f_sc COMMAND test_cortex_m4f_sc WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/tests)
  # sync_on_periph_write (board integration, 2026-12-18)
  add_executable(test_cortex_m4f_periph_sync tests/test_periph_sync.cpp)
  target_include_directories(test_cortex_m4f_periph_sync PRIVATE tests)
  target_link_libraries(test_cortex_m4f_periph_sync dt_cortex_m4f_sc)
  add_test(NAME cortex_m4f_periph_sync COMMAND test_cortex_m4f_periph_sync)
else()
  message(STATUS "SystemC not found: building only the core model, runner and core tests")
endif()
