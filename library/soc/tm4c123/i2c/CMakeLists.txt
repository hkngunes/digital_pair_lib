cmake_minimum_required(VERSION 3.16)
project(dt_tm4c123_i2c CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../../common ${CMAKE_BINARY_DIR}/dt_common)

add_library(dt_tm4c123_i2c_core src/i2c_core.cpp)
target_include_directories(dt_tm4c123_i2c_core PUBLIC include ${CMAKE_CURRENT_LIST_DIR}/../../../common/include)

enable_testing()
add_executable(test_tm4c123_i2c_core tests/test_core.cpp)
target_include_directories(test_tm4c123_i2c_core PRIVATE tests)
target_link_libraries(test_tm4c123_i2c_core dt_tm4c123_i2c_core)
add_test(NAME tm4c123_i2c_core COMMAND test_tm4c123_i2c_core)

if(SYSTEMC_INCLUDE_DIR AND SYSTEMC_LIBRARY)
  # I2C module + the generic transaction-level bus and register-file slave.
  add_library(dt_tm4c123_i2c_sc src/i2c_sc.cpp src/i2c_bus.cpp src/i2c_mem_slave.cpp)
  target_link_libraries(dt_tm4c123_i2c_sc PUBLIC dt_tm4c123_i2c_core dt_common)
  add_executable(test_tm4c123_i2c_sc tests/test_sc.cpp)
  target_include_directories(test_tm4c123_i2c_sc PRIVATE tests)
  target_link_libraries(test_tm4c123_i2c_sc dt_tm4c123_i2c_sc)
  add_test(NAME tm4c123_i2c_sc COMMAND test_tm4c123_i2c_sc)
else()
  message(STATUS "SystemC not found: building only the core model and its tests")
endif()
