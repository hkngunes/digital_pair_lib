cmake_minimum_required(VERSION 3.16)
project(dt_tm4c123_uart CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Shared layer (bus, irq, signal, clock, observability); needs SystemC for the
# SystemC parts, the core model only uses the plain C++ observability headers.
add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../../common ${CMAKE_BINARY_DIR}/dt_common)

# Core model: plain C++, no SystemC needed (the serial_frame header uses <tlm>
# only for the TLM extension, so the core still needs the SystemC include path).
add_library(dt_tm4c123_uart_core src/uart_core.cpp)
# Header paths only (no libsystemc link: its main() would demand sc_main).
target_include_directories(dt_tm4c123_uart_core PUBLIC include
  ${CMAKE_CURRENT_LIST_DIR}/../../../common/include)

enable_testing()
add_executable(test_tm4c123_uart_core tests/test_core.cpp)
target_include_directories(test_tm4c123_uart_core PRIVATE tests)
target_link_libraries(test_tm4c123_uart_core dt_tm4c123_uart_core)
add_test(NAME tm4c123_uart_core COMMAND test_tm4c123_uart_core)

if(SYSTEMC_INCLUDE_DIR AND SYSTEMC_LIBRARY)
  add_library(dt_tm4c123_uart_sc src/uart_sc.cpp src/serial_endpoint.cpp)
  target_link_libraries(dt_tm4c123_uart_sc PUBLIC dt_tm4c123_uart_core dt_common)
  add_executable(test_tm4c123_uart_sc tests/test_sc.cpp)
  target_include_directories(test_tm4c123_uart_sc PRIVATE tests)
  target_link_libraries(test_tm4c123_uart_sc dt_tm4c123_uart_sc)
  add_test(NAME tm4c123_uart_sc COMMAND test_tm4c123_uart_sc)
else()
  message(STATUS "SystemC not found: building only the core model and its tests")
endif()
