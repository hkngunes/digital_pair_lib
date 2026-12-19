cmake_minimum_required(VERSION 3.16)
project(dt_tm4c123_usb CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../../common ${CMAKE_BINARY_DIR}/dt_common)

# Device core + generic usb_txn link and host stub (dt::usb, proposed for common): plain C++.
add_library(dt_usb_link src/usb_host_stub.cpp)
target_include_directories(dt_usb_link PUBLIC include ${CMAKE_CURRENT_LIST_DIR}/../../../common/include)
add_library(dt_tm4c123_usb_core src/usb_core.cpp)
target_link_libraries(dt_tm4c123_usb_core PUBLIC dt_usb_link)

enable_testing()
add_executable(test_tm4c123_usb_core tests/test_core.cpp)
target_include_directories(test_tm4c123_usb_core PRIVATE tests)
target_link_libraries(test_tm4c123_usb_core dt_tm4c123_usb_core)
add_test(NAME tm4c123_usb_core COMMAND test_tm4c123_usb_core)

if(SYSTEMC_INCLUDE_DIR AND SYSTEMC_LIBRARY)
  add_library(dt_tm4c123_usb_sc src/usb_sc.cpp src/usb_host.cpp)
  target_link_libraries(dt_tm4c123_usb_sc PUBLIC dt_tm4c123_usb_core dt_common)
  add_executable(test_tm4c123_usb_sc tests/test_sc.cpp)
  target_include_directories(test_tm4c123_usb_sc PRIVATE tests)
  target_link_libraries(test_tm4c123_usb_sc dt_tm4c123_usb_sc)
  add_test(NAME tm4c123_usb_sc COMMAND test_tm4c123_usb_sc)
else()
  message(STATUS "SystemC not found: building only the core model and its tests")
endif()
