cmake_minimum_required(VERSION 3.16)
project(dt_rs485 CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(DT_LIB ${CMAKE_CURRENT_LIST_DIR}/../..)
add_subdirectory(${DT_LIB}/common ${CMAKE_BINARY_DIR}/dt_common)
# uart_frame convention headers (dt/serial/serial_frame*.hpp) live with the TM4C123 UART.
set(DT_UART ${DT_LIB}/soc/tm4c123/uart)

# Core model: plain C++, no SystemC needed.
add_library(dt_rs485_core src/rs485_core.cpp)
target_include_directories(dt_rs485_core PUBLIC include ${DT_LIB}/common/include ${DT_UART}/include)

enable_testing()
add_executable(test_rs485_core tests/test_core.cpp)
target_include_directories(test_rs485_core PRIVATE tests)
target_link_libraries(test_rs485_core dt_rs485_core)
add_test(NAME rs485_core COMMAND test_rs485_core)

# SystemC component. Scenario tests use the serial endpoint (virtual COM port) and the TM4C123
# UART model as the nodes behind the transceivers.
if(SYSTEMC_INCLUDE_DIR AND SYSTEMC_LIBRARY)
  add_library(dt_rs485_sc src/rs485_sc.cpp)
  target_link_libraries(dt_rs485_sc PUBLIC dt_rs485_core dt_common)
  add_executable(test_rs485_sc tests/test_sc.cpp ${DT_UART}/src/serial_endpoint.cpp)
  target_include_directories(test_rs485_sc PRIVATE tests)
  target_link_libraries(test_rs485_sc dt_rs485_sc)
  add_test(NAME rs485_sc COMMAND test_rs485_sc)
  add_executable(test_rs485_with_tm4c123_uart tests/test_with_tm4c123_uart.cpp
                 ${DT_UART}/src/uart_core.cpp ${DT_UART}/src/uart_sc.cpp ${DT_UART}/src/serial_endpoint.cpp)
  target_include_directories(test_rs485_with_tm4c123_uart PRIVATE tests)
  target_link_libraries(test_rs485_with_tm4c123_uart dt_rs485_sc)
  add_test(NAME rs485_with_tm4c123_uart COMMAND test_rs485_with_tm4c123_uart)
else()
  message(STATUS "SystemC not found: building only the core model and its tests")
endif()
