cmake_minimum_required(VERSION 3.16)
project(dt_ltc6993 CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(DT_LIB ${CMAKE_CURRENT_LIST_DIR}/../..)
add_subdirectory(${DT_LIB}/common ${CMAKE_BINARY_DIR}/dt_common)

# Core model: plain C++, no SystemC needed.
add_library(dt_ltc6993_core src/ltc6993_core.cpp)
target_include_directories(dt_ltc6993_core PUBLIC include ${DT_LIB}/common/include)

enable_testing()
add_executable(test_ltc6993_core tests/test_core.cpp)
target_include_directories(test_ltc6993_core PRIVATE tests)
target_link_libraries(test_ltc6993_core dt_ltc6993_core)
add_test(NAME ltc6993_core COMMAND test_ltc6993_core)

# SystemC component and the watchdog scenario test.
if(SYSTEMC_INCLUDE_DIR AND SYSTEMC_LIBRARY)
  add_library(dt_ltc6993_sc src/ltc6993_sc.cpp)
  target_link_libraries(dt_ltc6993_sc PUBLIC dt_ltc6993_core dt_common)
  add_executable(test_ltc6993_sc tests/test_sc.cpp)
  target_include_directories(test_ltc6993_sc PRIVATE tests)
  target_link_libraries(test_ltc6993_sc dt_ltc6993_sc)
  add_test(NAME ltc6993_sc COMMAND test_ltc6993_sc)
else()
  message(STATUS "SystemC not found: building only the core model and its tests")
endif()
