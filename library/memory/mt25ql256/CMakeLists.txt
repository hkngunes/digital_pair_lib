cmake_minimum_required(VERSION 3.16)
project(dt_mt25ql256 CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(DT_LIB ${CMAKE_CURRENT_LIST_DIR}/../..)
add_subdirectory(${DT_LIB}/common ${CMAKE_BINARY_DIR}/dt_common)

# Core model: plain C++, no SystemC needed.
add_library(dt_mt25ql256_core src/mt25ql256_core.cpp)
target_include_directories(dt_mt25ql256_core PUBLIC include ${DT_LIB}/common/include)

enable_testing()
add_executable(test_mt25ql256_core tests/test_core.cpp)
target_include_directories(test_mt25ql256_core PRIVATE tests)
target_link_libraries(test_mt25ql256_core dt_mt25ql256_core)
add_test(NAME mt25ql256_core COMMAND test_mt25ql256_core)

# SystemC/TLM component. spi_link.hpp and spi_cs_demux still live next to the TM4C123 SSI
# model (library/common/PROPOSALS_ssi_i2c.md P-1, P-2); the scenario test also uses that SSI
# as a single-lane master.
if(SYSTEMC_INCLUDE_DIR AND SYSTEMC_LIBRARY)
  set(DT_SSI ${DT_LIB}/soc/tm4c123/ssi)
  add_library(dt_mt25ql256_sc src/mt25ql256_sc.cpp)
  target_include_directories(dt_mt25ql256_sc PUBLIC ${DT_SSI}/include)
  target_link_libraries(dt_mt25ql256_sc PUBLIC dt_mt25ql256_core dt_common)
  add_executable(test_mt25ql256_sc tests/test_sc.cpp ${DT_SSI}/src/ssi_core.cpp ${DT_SSI}/src/ssi_sc.cpp
                 ${DT_SSI}/src/spi_cs_demux.cpp)
  target_include_directories(test_mt25ql256_sc PRIVATE tests)
  target_link_libraries(test_mt25ql256_sc dt_mt25ql256_sc)
  add_test(NAME mt25ql256_sc COMMAND test_mt25ql256_sc)
else()
  message(STATUS "SystemC not found: building only the core model and its tests")
endif()
