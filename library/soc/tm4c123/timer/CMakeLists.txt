cmake_minimum_required(VERSION 3.16)
project(dt_tm4c123_timer CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Shared layer (bus, irq, signal, clock, observability).
add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../../common ${CMAKE_BINARY_DIR}/dt_common)

# Core model: plain C++, no SystemC (header paths only; libsystemc's main() would demand sc_main).
add_library(dt_tm4c123_timer_core src/gptm_core.cpp)
target_include_directories(dt_tm4c123_timer_core PUBLIC include ${CMAKE_CURRENT_LIST_DIR}/../../../common/include)

enable_testing()
add_executable(test_dt_tm4c123_timer_core tests/test_core.cpp)
target_include_directories(test_dt_tm4c123_timer_core PRIVATE tests)
target_link_libraries(test_dt_tm4c123_timer_core dt_tm4c123_timer_core)
add_test(NAME dt_tm4c123_timer_core COMMAND test_dt_tm4c123_timer_core)

if(SYSTEMC_INCLUDE_DIR AND SYSTEMC_LIBRARY)
  add_library(dt_tm4c123_timer src/gptm_sc.cpp)
  target_link_libraries(dt_tm4c123_timer PUBLIC dt_tm4c123_timer_core dt_common)
  add_executable(test_dt_tm4c123_timer_sc tests/test_sc.cpp)
  target_include_directories(test_dt_tm4c123_timer_sc PRIVATE tests)
  target_link_libraries(test_dt_tm4c123_timer_sc dt_tm4c123_timer)
  add_test(NAME dt_tm4c123_timer_sc COMMAND test_dt_tm4c123_timer_sc)
else()
  message(STATUS "SystemC not found: building only the core model and its tests")
endif()

# Optional integration test with the sysctl and watchdog models (sources compiled in directly).
set(DT_SYSCTL_DIR ${CMAKE_CURRENT_LIST_DIR}/../sysctl)
set(DT_WDT_DIR ${CMAKE_CURRENT_LIST_DIR}/../watchdog)
if(SYSTEMC_INCLUDE_DIR AND SYSTEMC_LIBRARY AND EXISTS ${DT_SYSCTL_DIR}/src/sysctl_sc.cpp AND EXISTS ${DT_WDT_DIR}/src/wdt_sc.cpp)
  add_executable(test_dt_tm4c123_timer_board tests/test_board_sysctl.cpp
    ${DT_SYSCTL_DIR}/src/sysctl_core.cpp ${DT_SYSCTL_DIR}/src/sysctl_sc.cpp
    ${DT_WDT_DIR}/src/wdt_core.cpp ${DT_WDT_DIR}/src/wdt_sc.cpp)
  target_include_directories(test_dt_tm4c123_timer_board PRIVATE tests ${DT_SYSCTL_DIR}/include ${DT_SYSCTL_DIR}/tests ${DT_WDT_DIR}/include)
  target_link_libraries(test_dt_tm4c123_timer_board dt_tm4c123_timer)
  add_test(NAME dt_tm4c123_timer_board COMMAND test_dt_tm4c123_timer_board)
endif()
