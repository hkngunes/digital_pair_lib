cmake_minimum_required(VERSION 3.16)
project(dt_quadrature_encoder CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../common ${CMAKE_BINARY_DIR}/dt_common)

add_library(dt_quadrature_encoder_core src/encoder_core.cpp)
target_include_directories(dt_quadrature_encoder_core PUBLIC include)

enable_testing()
add_executable(test_quadrature_encoder_core tests/test_core.cpp)
target_include_directories(test_quadrature_encoder_core PRIVATE tests)
target_link_libraries(test_quadrature_encoder_core dt_quadrature_encoder_core)
add_test(NAME quadrature_encoder_core COMMAND test_quadrature_encoder_core)

if(SYSTEMC_INCLUDE_DIR AND SYSTEMC_LIBRARY)
  add_library(dt_quadrature_encoder_sc src/encoder_sc.cpp)
  target_link_libraries(dt_quadrature_encoder_sc PUBLIC dt_quadrature_encoder_core dt_common)
  add_executable(test_quadrature_encoder_sc tests/test_sc.cpp)
  target_include_directories(test_quadrature_encoder_sc PRIVATE tests)
  target_link_libraries(test_quadrature_encoder_sc dt_quadrature_encoder_sc)
  add_test(NAME quadrature_encoder_sc COMMAND test_quadrature_encoder_sc)
endif()
