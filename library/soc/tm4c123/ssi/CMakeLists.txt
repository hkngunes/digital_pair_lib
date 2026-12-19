cmake_minimum_required(VERSION 3.16)
project(dt_tm4c123_ssi CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Shared layer (bus, irq, signal, clock, observability).
add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../../common ${CMAKE_BINARY_DIR}/dt_common)

# Core model: plain C++ (only the header-only observability part of dt_common).
add_library(dt_tm4c123_ssi_core src/ssi_core.cpp)
target_include_directories(dt_tm4c123_ssi_core PUBLIC include ${CMAKE_CURRENT_LIST_DIR}/../../../common/include)

enable_testing()
add_executable(test_tm4c123_ssi_core tests/test_core.cpp)
target_include_directories(test_tm4c123_ssi_core PRIVATE tests)
target_link_libraries(test_tm4c123_ssi_core dt_tm4c123_ssi_core)
add_test(NAME tm4c123_ssi_core COMMAND test_tm4c123_ssi_core)

if(SYSTEMC_INCLUDE_DIR AND SYSTEMC_LIBRARY)
  add_library(dt_tm4c123_ssi_sc src/ssi_sc.cpp src/spi_cs_demux.cpp)
  target_link_libraries(dt_tm4c123_ssi_sc PUBLIC dt_tm4c123_ssi_core dt_common)

  # The SystemC scenarios use the AS5048A sensor model (library/sensors/as5048a).
  set(AS5048A_DIR ${CMAKE_CURRENT_LIST_DIR}/../../../sensors/as5048a)
  add_executable(test_tm4c123_ssi_sc tests/test_sc.cpp
                 ${AS5048A_DIR}/src/as5048a_core.cpp ${AS5048A_DIR}/src/angle_stimulus.cpp
                 ${AS5048A_DIR}/src/as5048a_sc.cpp)
  target_include_directories(test_tm4c123_ssi_sc PRIVATE tests ${AS5048A_DIR}/include)
  target_link_libraries(test_tm4c123_ssi_sc dt_tm4c123_ssi_sc)
  add_test(NAME tm4c123_ssi_sc COMMAND test_tm4c123_ssi_sc)
else()
  message(STATUS "SystemC not found: building only the core model and its tests")
endif()
