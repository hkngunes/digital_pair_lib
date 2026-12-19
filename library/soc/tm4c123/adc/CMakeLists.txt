# library/soc/tm4c123/adc: TM4C123GH6PM ADC module model (ADC0/ADC1) + internal temperature sensor.
cmake_minimum_required(VERSION 3.16)
project(dt_tm4c123_adc CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
enable_testing()

set(DT_LIB ${CMAKE_CURRENT_LIST_DIR}/../../..)
if(NOT TARGET dt_common)
  add_subdirectory(${DT_LIB}/common ${CMAKE_BINARY_DIR}/dt_common)
endif()

# Core model: plain C++ (uses only the header-only dt/obs/hub.hpp, no SystemC).
add_library(dt_tm4c123_adc_core src/adc_core.cpp)
target_include_directories(dt_tm4c123_adc_core PUBLIC include ${DT_LIB}/common/include)

add_executable(test_tm4c123_adc_core tests/test_core.cpp)
target_include_directories(test_tm4c123_adc_core PRIVATE tests)
target_link_libraries(test_tm4c123_adc_core dt_tm4c123_adc_core)
add_test(NAME tm4c123_adc_core COMMAND test_tm4c123_adc_core)

# SystemC/TLM component (needs SystemC through dt_common).
find_path(SYSTEMC_INCLUDE_DIR systemc HINTS $ENV{SYSTEMC_HOME}/include)
if(SYSTEMC_INCLUDE_DIR)
  add_library(dt_tm4c123_adc src/adc_sc.cpp)
  target_include_directories(dt_tm4c123_adc PUBLIC include)
  target_link_libraries(dt_tm4c123_adc PUBLIC dt_tm4c123_adc_core dt_common)

  add_executable(test_tm4c123_adc_sc tests/test_sc.cpp)
  target_include_directories(test_tm4c123_adc_sc PRIVATE tests)
  target_link_libraries(test_tm4c123_adc_sc dt_tm4c123_adc)
  add_test(NAME tm4c123_adc_sc COMMAND test_tm4c123_adc_sc)
else()
  message(STATUS "SystemC not found: building only the ADC core model and its tests")
endif()
