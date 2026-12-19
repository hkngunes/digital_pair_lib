cmake_minimum_required(VERSION 3.16)
project(dt_tm4c123_udma CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Shared layer (bus, irq, signal, clock, observability).
if(NOT TARGET dt_common)
  add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../../common ${CMAKE_BINARY_DIR}/dt_common)
endif()

# Core model: plain C++, no SystemC (header paths only; libsystemc's main() would demand sc_main).
add_library(dt_tm4c123_udma_core src/udma_core.cpp)
target_include_directories(dt_tm4c123_udma_core PUBLIC include ${CMAKE_CURRENT_LIST_DIR}/../../../common/include)

enable_testing()
add_executable(test_dt_tm4c123_udma_core tests/test_core.cpp)
target_include_directories(test_dt_tm4c123_udma_core PRIVATE tests)
target_link_libraries(test_dt_tm4c123_udma_core dt_tm4c123_udma_core)
add_test(NAME dt_tm4c123_udma_core COMMAND test_dt_tm4c123_udma_core)

if(SYSTEMC_INCLUDE_DIR AND SYSTEMC_LIBRARY)
  add_library(dt_tm4c123_udma src/udma_sc.cpp)
  target_link_libraries(dt_tm4c123_udma PUBLIC dt_tm4c123_udma_core dt_common)
  add_executable(test_dt_tm4c123_udma_sc tests/test_sc.cpp)
  target_include_directories(test_dt_tm4c123_udma_sc PRIVATE tests)
  target_link_libraries(test_dt_tm4c123_udma_sc dt_tm4c123_udma)
  add_test(NAME dt_tm4c123_udma_sc COMMAND test_dt_tm4c123_udma_sc)

  # Board-level check with the real UART model (sources compiled in, no extra project).
  set(UART_DIR ${CMAKE_CURRENT_LIST_DIR}/../uart)
  if(EXISTS ${UART_DIR}/src/uart_sc.cpp)
    add_executable(test_dt_tm4c123_udma_board_uart tests/test_board_uart.cpp
      ${UART_DIR}/src/uart_core.cpp ${UART_DIR}/src/uart_sc.cpp ${UART_DIR}/src/serial_endpoint.cpp)
    target_include_directories(test_dt_tm4c123_udma_board_uart PRIVATE tests ${UART_DIR}/include)
    target_link_libraries(test_dt_tm4c123_udma_board_uart dt_tm4c123_udma)
    add_test(NAME dt_tm4c123_udma_board_uart COMMAND test_dt_tm4c123_udma_board_uart)
  endif()
else()
  message(STATUS "SystemC not found: building only the core model and its tests")
endif()
