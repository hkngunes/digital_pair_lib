cmake_minimum_required(VERSION 3.16)
project(dt_tm4c123_pwm CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Shared layer (irq, signal, clock, observability).
add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../../common ${CMAKE_BINARY_DIR}/dt_common)

# Core model: plain C++, only the header-only observability part of library/common.
add_library(dt_tm4c123_pwm_core src/pwm_core.cpp)
target_include_directories(dt_tm4c123_pwm_core PUBLIC include ${CMAKE_CURRENT_LIST_DIR}/../../../common/include)

enable_testing()
add_executable(test_tm4c123_pwm_core tests/test_core.cpp)
target_include_directories(test_tm4c123_pwm_core PRIVATE tests)
target_link_libraries(test_tm4c123_pwm_core dt_tm4c123_pwm_core)
add_test(NAME tm4c123_pwm_core COMMAND test_tm4c123_pwm_core)

if(SYSTEMC_INCLUDE_DIR AND SYSTEMC_LIBRARY)
  add_library(dt_tm4c123_pwm_sc src/pwm_sc.cpp)
  target_link_libraries(dt_tm4c123_pwm_sc PUBLIC dt_tm4c123_pwm_core dt_common)
  add_executable(test_tm4c123_pwm_sc tests/test_sc.cpp)
  target_include_directories(test_tm4c123_pwm_sc PRIVATE tests)
  target_link_libraries(test_tm4c123_pwm_sc dt_tm4c123_pwm_sc)
  add_test(NAME tm4c123_pwm_sc COMMAND test_tm4c123_pwm_sc)

  # Integration with the sibling GPIO model and the LaunchPad RGB LED (if present).
  set(GPIO_DIR ${CMAKE_CURRENT_LIST_DIR}/../gpio)
  set(BP_DIR ${CMAKE_CURRENT_LIST_DIR}/../../../board_parts)
  if(EXISTS ${GPIO_DIR}/src/gpio_sc.cpp AND EXISTS ${BP_DIR}/src/led.cpp)
    add_executable(test_tm4c123_pwm_launchpad_led tests/test_launchpad_led.cpp
      ${GPIO_DIR}/src/gpio_core.cpp ${GPIO_DIR}/src/gpio_sc.cpp ${BP_DIR}/src/led.cpp)
    target_include_directories(test_tm4c123_pwm_launchpad_led PRIVATE tests ${GPIO_DIR}/include ${BP_DIR}/include)
    target_link_libraries(test_tm4c123_pwm_launchpad_led dt_tm4c123_pwm_sc)
    add_test(NAME tm4c123_pwm_launchpad_led COMMAND test_tm4c123_pwm_launchpad_led)
  endif()
else()
  message(STATUS "SystemC not found: building only the core model and its tests")
endif()
