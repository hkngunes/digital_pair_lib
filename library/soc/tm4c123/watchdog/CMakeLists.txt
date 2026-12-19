cmake_minimum_required(VERSION 3.16)
project(dt_tm4c123_watchdog CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Shared layer (bus, irq, signal, clock, observability).
add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../../common ${CMAKE_BINARY_DIR}/dt_common)

# Core model: plain C++, no SystemC (header paths only; libsystemc's main() would demand sc_main).
add_library(dt_tm4c123_watchdog_core src/wdt_core.cpp)
target_include_directories(dt_tm4c123_watchdog_core PUBLIC include ${CMAKE_CURRENT_LIST_DIR}/../../../common/include)

enable_testing()
add_executable(test_dt_tm4c123_watchdog_core tests/test_core.cpp)
target_include_directories(test_dt_tm4c123_watchdog_core PRIVATE tests)
target_link_libraries(test_dt_tm4c123_watchdog_core dt_tm4c123_watchdog_core)
add_test(NAME dt_tm4c123_watchdog_core COMMAND test_dt_tm4c123_watchdog_core)

if(SYSTEMC_INCLUDE_DIR AND SYSTEMC_LIBRARY)
  add_library(dt_tm4c123_watchdog src/wdt_sc.cpp)
  target_link_libraries(dt_tm4c123_watchdog PUBLIC dt_tm4c123_watchdog_core dt_common)
  add_executable(test_dt_tm4c123_watchdog_sc tests/test_sc.cpp)
  target_include_directories(test_dt_tm4c123_watchdog_sc PRIVATE tests)
  target_link_libraries(test_dt_tm4c123_watchdog_sc dt_tm4c123_watchdog)
  add_test(NAME dt_tm4c123_watchdog_sc COMMAND test_dt_tm4c123_watchdog_sc)
else()
  message(STATUS "SystemC not found: building only the core model and its tests")
endif()
