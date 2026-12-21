cmake_minimum_required(VERSION 3.16)
project(dt_oscillator CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(DT_LIB ${CMAKE_CURRENT_LIST_DIR}/../..)
add_subdirectory(${DT_LIB}/common ${CMAKE_BINARY_DIR}/dt_common)

# Core model: plain C++, no SystemC needed.
add_library(dt_oscillator_core src/oscillator_core.cpp)
target_include_directories(dt_oscillator_core PUBLIC include ${DT_LIB}/common/include)

enable_testing()
add_executable(test_oscillator_core tests/test_core.cpp)
target_include_directories(test_oscillator_core PRIVATE tests)
target_link_libraries(test_oscillator_core dt_oscillator_core)
add_test(NAME oscillator_core COMMAND test_oscillator_core)

# SystemC component; the scenario drives a clock input and pulls OE with a board_parts button.
if(SYSTEMC_INCLUDE_DIR AND SYSTEMC_LIBRARY)
  add_library(dt_oscillator_sc src/oscillator_sc.cpp)
  target_link_libraries(dt_oscillator_sc PUBLIC dt_oscillator_core dt_common)
  set(DT_BP ${DT_LIB}/board_parts)
  add_executable(test_oscillator_sc tests/test_sc.cpp ${DT_BP}/src/push_button.cpp)
  target_include_directories(test_oscillator_sc PRIVATE tests ${DT_BP}/include)
  target_link_libraries(test_oscillator_sc dt_oscillator_sc)
  add_test(NAME oscillator_sc COMMAND test_oscillator_sc)
else()
  message(STATUS "SystemC not found: building only the core model and its tests")
endif()
