cmake_minimum_required(VERSION 3.16)
project(dt_tm4c123_sysctl CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Shared layer (header-only, brings SystemC include/lib when found).
add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../../common ${CMAKE_BINARY_DIR}/dt_common)

# Core model: plain C++ (uses only dt/obs headers from the common layer).
add_library(dt_tm4c123_sysctl_core src/sysctl_core.cpp)
target_include_directories(dt_tm4c123_sysctl_core PUBLIC include ${CMAKE_CURRENT_LIST_DIR}/../../../common/include)

enable_testing()
add_executable(test_tm4c123_sysctl_core tests/test_core.cpp)
target_include_directories(test_tm4c123_sysctl_core PRIVATE tests)
target_link_libraries(test_tm4c123_sysctl_core dt_tm4c123_sysctl_core)
add_test(NAME tm4c123_sysctl_core COMMAND test_tm4c123_sysctl_core)

# SystemC/TLM component.
if(SYSTEMC_INCLUDE_DIR AND SYSTEMC_LIBRARY)
  add_library(dt_tm4c123_sysctl src/sysctl_sc.cpp)
  target_link_libraries(dt_tm4c123_sysctl PUBLIC dt_tm4c123_sysctl_core dt_common)
  add_executable(test_tm4c123_sysctl_sc tests/test_sc.cpp)
  target_include_directories(test_tm4c123_sysctl_sc PRIVATE tests)
  target_link_libraries(test_tm4c123_sysctl_sc dt_tm4c123_sysctl)
  add_test(NAME tm4c123_sysctl_sc COMMAND test_tm4c123_sysctl_sc)
  add_executable(test_tm4c123_sysctl_nv_forward tests/test_nv_forward.cpp)
  target_include_directories(test_tm4c123_sysctl_nv_forward PRIVATE tests)
  target_link_libraries(test_tm4c123_sysctl_nv_forward dt_tm4c123_sysctl)
  add_test(NAME tm4c123_sysctl_nv_forward COMMAND test_tm4c123_sysctl_nv_forward)
  # Ports added by the board integration (adc_clk_hz, usbpll_hz, por), 2026-12-18
  add_executable(test_tm4c123_sysctl_board_ports tests/test_board_ports.cpp)
  target_include_directories(test_tm4c123_sysctl_board_ports PRIVATE tests)
  target_link_libraries(test_tm4c123_sysctl_board_ports dt_tm4c123_sysctl)
  add_test(NAME tm4c123_sysctl_board_ports COMMAND test_tm4c123_sysctl_board_ports)
else()
  message(STATUS "SystemC not found: building only the sysctl core model and its tests")
endif()
