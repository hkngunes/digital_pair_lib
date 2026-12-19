cmake_minimum_required(VERSION 3.16)
project(dt_tm4c123_hibernation CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Shared layer (bus, irq, signal, clock, observability).
if(NOT TARGET dt_common)
  add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../../common ${CMAKE_BINARY_DIR}/dt_common)
endif()

# Core model: plain C++, no SystemC (header paths only; libsystemc's main() would demand sc_main).
add_library(dt_tm4c123_hibernation_core src/hib_core.cpp)
target_include_directories(dt_tm4c123_hibernation_core PUBLIC include ${CMAKE_CURRENT_LIST_DIR}/../../../common/include)

enable_testing()
add_executable(test_dt_tm4c123_hibernation_core tests/test_core.cpp)
target_include_directories(test_dt_tm4c123_hibernation_core PRIVATE tests)
target_link_libraries(test_dt_tm4c123_hibernation_core dt_tm4c123_hibernation_core)
add_test(NAME dt_tm4c123_hibernation_core COMMAND test_dt_tm4c123_hibernation_core)

if(SYSTEMC_INCLUDE_DIR AND SYSTEMC_LIBRARY)
  add_library(dt_tm4c123_hibernation src/hib_sc.cpp)
  target_link_libraries(dt_tm4c123_hibernation PUBLIC dt_tm4c123_hibernation_core dt_common)
  add_executable(test_dt_tm4c123_hibernation_sc tests/test_sc.cpp)
  target_include_directories(test_dt_tm4c123_hibernation_sc PRIVATE tests)
  target_link_libraries(test_dt_tm4c123_hibernation_sc dt_tm4c123_hibernation)
  add_test(NAME dt_tm4c123_hibernation_sc COMMAND test_dt_tm4c123_hibernation_sc)
else()
  message(STATUS "SystemC not found: building only the core model and its tests")
endif()
