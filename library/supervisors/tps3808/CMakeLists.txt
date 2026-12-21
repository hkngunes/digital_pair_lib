cmake_minimum_required(VERSION 3.16)
project(dt_tps3808 CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(DT_LIB ${CMAKE_CURRENT_LIST_DIR}/../..)
add_subdirectory(${DT_LIB}/common ${CMAKE_BINARY_DIR}/dt_common)

# Core model: plain C++, no SystemC needed.
add_library(dt_tps3808_core src/tps3808_core.cpp)
target_include_directories(dt_tps3808_core PUBLIC include ${DT_LIB}/common/include)

enable_testing()
add_executable(test_tps3808_core tests/test_core.cpp)
target_include_directories(test_tps3808_core PRIVATE tests)
target_link_libraries(test_tps3808_core dt_tps3808_core)
add_test(NAME tps3808_core COMMAND test_tps3808_core)

# SystemC component. The scenario test drives a TM4C123 system control model through rst and
# shares RESET/MR wires with board_parts buttons; a second test pairs it with the LTC6993.
if(SYSTEMC_INCLUDE_DIR AND SYSTEMC_LIBRARY)
  add_library(dt_tps3808_sc src/tps3808_sc.cpp)
  target_link_libraries(dt_tps3808_sc PUBLIC dt_tps3808_core dt_common)
  set(DT_SYSCTL ${DT_LIB}/soc/tm4c123/sysctl)
  set(DT_BP ${DT_LIB}/board_parts)
  add_executable(test_tps3808_sc tests/test_sc.cpp ${DT_SYSCTL}/src/sysctl_core.cpp ${DT_SYSCTL}/src/sysctl_sc.cpp
                 ${DT_BP}/src/push_button.cpp ${DT_BP}/src/reset_button.cpp)
  target_include_directories(test_tps3808_sc PRIVATE tests ${DT_SYSCTL}/include ${DT_BP}/include)
  target_link_libraries(test_tps3808_sc dt_tps3808_sc)
  add_test(NAME tps3808_sc COMMAND test_tps3808_sc)
  # Used together with the LTC6993 watchdog (library/timers/ltc6993): OUT -> MR on one wire.
  set(DT_LTC ${DT_LIB}/timers/ltc6993)
  add_executable(test_tps3808_with_ltc6993 tests/test_with_ltc6993.cpp ${DT_LTC}/src/ltc6993_core.cpp
                 ${DT_LTC}/src/ltc6993_sc.cpp ${DT_BP}/src/push_button.cpp)
  target_include_directories(test_tps3808_with_ltc6993 PRIVATE tests ${DT_LTC}/include ${DT_BP}/include)
  target_link_libraries(test_tps3808_with_ltc6993 dt_tps3808_sc)
  add_test(NAME tps3808_with_ltc6993 COMMAND test_tps3808_with_ltc6993)
else()
  message(STATUS "SystemC not found: building only the core model and its tests")
endif()
