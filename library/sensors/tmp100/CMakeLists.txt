cmake_minimum_required(VERSION 3.16)
project(dt_tmp100 CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(DT_LIB ${CMAKE_CURRENT_LIST_DIR}/../..)
add_subdirectory(${DT_LIB}/common ${CMAKE_BINARY_DIR}/dt_common)

# Core model: plain C++, no SystemC needed.
add_library(dt_tmp100_core src/tmp100_core.cpp)
target_include_directories(dt_tmp100_core PUBLIC include ${DT_LIB}/common/include)

enable_testing()
add_executable(test_tmp100_core tests/test_core.cpp)
target_include_directories(test_tmp100_core PRIVATE tests)
target_link_libraries(test_tmp100_core dt_tmp100_core)
add_test(NAME tmp100_core COMMAND test_tmp100_core)

# SystemC/TLM component. The i2c_link interface and the I2C bus still live next to the
# TM4C123 I2C model (library/common/PROPOSALS_ssi_i2c.md P-3); the scenario test also uses
# that I2C module as the master.
if(SYSTEMC_INCLUDE_DIR AND SYSTEMC_LIBRARY)
  set(DT_I2C ${DT_LIB}/soc/tm4c123/i2c)
  add_library(dt_tmp100_sc src/tmp100_sc.cpp)
  target_include_directories(dt_tmp100_sc PUBLIC ${DT_I2C}/include)
  target_link_libraries(dt_tmp100_sc PUBLIC dt_tmp100_core dt_common)
  add_executable(test_tmp100_sc tests/test_sc.cpp ${DT_I2C}/src/i2c_core.cpp ${DT_I2C}/src/i2c_sc.cpp
                 ${DT_I2C}/src/i2c_bus.cpp ${DT_I2C}/src/i2c_mem_slave.cpp)
  target_include_directories(test_tmp100_sc PRIVATE tests)
  target_link_libraries(test_tmp100_sc dt_tmp100_sc)
  add_test(NAME tmp100_sc COMMAND test_tmp100_sc)
else()
  message(STATUS "SystemC not found: building only the core model and its tests")
endif()
