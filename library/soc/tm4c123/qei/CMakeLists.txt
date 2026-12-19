cmake_minimum_required(VERSION 3.16)
project(dt_tm4c123_qei CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../../common ${CMAKE_BINARY_DIR}/dt_common)

add_library(dt_tm4c123_qei_core src/qei_core.cpp)
target_include_directories(dt_tm4c123_qei_core PUBLIC include ${CMAKE_CURRENT_LIST_DIR}/../../../common/include)

enable_testing()
add_executable(test_tm4c123_qei_core tests/test_core.cpp)
target_include_directories(test_tm4c123_qei_core PRIVATE tests)
target_link_libraries(test_tm4c123_qei_core dt_tm4c123_qei_core)
add_test(NAME tm4c123_qei_core COMMAND test_tm4c123_qei_core)

if(SYSTEMC_INCLUDE_DIR AND SYSTEMC_LIBRARY)
  add_library(dt_tm4c123_qei_sc src/qei_sc.cpp)
  target_link_libraries(dt_tm4c123_qei_sc PUBLIC dt_tm4c123_qei_core dt_common)
  # The scenario test drives the QEI with the generic quadrature encoder (library/sensors).
  set(ENC_DIR ${CMAKE_CURRENT_LIST_DIR}/../../../sensors/quadrature_encoder)
  add_executable(test_tm4c123_qei_sc tests/test_sc.cpp ${ENC_DIR}/src/encoder_core.cpp ${ENC_DIR}/src/encoder_sc.cpp)
  target_include_directories(test_tm4c123_qei_sc PRIVATE tests ${ENC_DIR}/include)
  target_link_libraries(test_tm4c123_qei_sc dt_tm4c123_qei_sc)
  add_test(NAME tm4c123_qei_sc COMMAND test_tm4c123_qei_sc)
else()
  message(STATUS "SystemC not found: building only the core model and its tests")
endif()
