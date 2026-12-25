# library/soc/f28388d/device - TMS320F28388D: CPU1 + CPU2 + CM on one time line (plan step M5,
# first delivery): both IPC channels at once, SCI A-D by CPUSEL5, GPIO pins by GPxCSEL.
# Runner f28388d_run.
cmake_minimum_required(VERSION 3.16)
project(dt_f28388d_device CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(NOT TARGET dt_f28388d_cpu1)
  add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../cpu1 ${CMAKE_BINARY_DIR}/f28388d_cpu1)
endif()
if(NOT TARGET dt_f28388d_cpu2)
  add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../cpu2 ${CMAKE_BINARY_DIR}/f28388d_cpu2)
endif()
if(NOT TARGET dt_f28388d_cm)
  add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../cm ${CMAKE_BINARY_DIR}/f28388d_cm)
endif()

add_library(dt_f28388d_device src/device.cpp)
target_include_directories(dt_f28388d_device PUBLIC include)
target_link_libraries(dt_f28388d_device PUBLIC dt_f28388d_cpu1 dt_f28388d_cpu2 dt_f28388d_cm)
target_compile_options(dt_f28388d_device PRIVATE -Wall -Wextra -Wno-unused-parameter)

add_executable(f28388d_run tools/f28388d_run.cpp)
target_link_libraries(f28388d_run dt_f28388d_device)

enable_testing()
add_executable(test_f28388d_device tests/test_device.cpp)
target_link_libraries(test_f28388d_device dt_f28388d_device)
add_test(NAME f28388d_device COMMAND test_f28388d_device WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/tests)
# M6: control peripherals (ePWM, ADC, eQEP, CMPSS) on CPU1 and CPU2
add_executable(test_f28388d_m6 tests/test_m6.cpp)
target_link_libraries(test_f28388d_m6 dt_f28388d_device)
add_test(NAME f28388d_m6 COMMAND test_f28388d_m6 WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/tests)

# EMIF1 data bus: both C28x cores against a register file on CS2
add_executable(test_f28388d_emif_bus tests/test_emif_bus.cpp)
target_link_libraries(test_f28388d_emif_bus dt_f28388d_device)
add_test(NAME f28388d_emif_bus COMMAND test_f28388d_emif_bus)
# FPGA -> DSP interrupt line: GPIO -> input X-BAR -> XINT1-5 -> PIE of both C28x cores
add_executable(test_f28388d_irq tests/test_irq.cpp)
target_link_libraries(test_f28388d_irq dt_f28388d_device)
add_test(NAME f28388d_irq COMMAND test_f28388d_irq)

if(SYSTEMC_LIBRARY AND SYSTEMC_INCLUDE_DIR AND TARGET dt_common)
  add_library(dt_f28388d_sc src/f28388d_sc.cpp)
  # SerialFrame (character-level UART/SCI protocol): the TM4C UART model's header, as F28379D
  target_include_directories(dt_f28388d_sc PUBLIC ${CMAKE_CURRENT_LIST_DIR}/../../tm4c123/uart/include)
  # i2c_link and spi_link (M8): the TM4C I2C / SSI models' headers (link conventions, header only)
  target_include_directories(dt_f28388d_sc PUBLIC ${CMAKE_CURRENT_LIST_DIR}/../../tm4c123/i2c/include
                             ${CMAKE_CURRENT_LIST_DIR}/../../tm4c123/ssi/include)
  # emif_cycle_tlm.hpp: what an EMIF cycle carries to the board (header only)
  target_include_directories(dt_f28388d_sc PUBLIC ${CMAKE_CURRENT_LIST_DIR}/../../../fpga/bridges/emif16/include)
  target_link_libraries(dt_f28388d_sc PUBLIC dt_f28388d_device dt_common)
  add_executable(test_f28388d_sc tests/test_sc.cpp)
  target_link_libraries(test_f28388d_sc dt_f28388d_sc)
  add_test(NAME f28388d_sc COMMAND test_f28388d_sc WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/tests)
  # M6: the control peripherals on a board with the quadrature encoder part and a motor model
  set(_qe ${CMAKE_CURRENT_LIST_DIR}/../../../sensors/quadrature_encoder)
  if(NOT TARGET dt_quadrature_encoder_sc)
    add_library(dt_quadrature_encoder_sc ${_qe}/src/encoder_core.cpp ${_qe}/src/encoder_sc.cpp)
    target_include_directories(dt_quadrature_encoder_sc PUBLIC ${_qe}/include)
    target_link_libraries(dt_quadrature_encoder_sc PUBLIC dt_common)
  endif()
  add_executable(test_f28388d_sc_m6 tests/test_sc_m6.cpp)
  target_link_libraries(test_f28388d_sc_m6 dt_f28388d_sc dt_quadrature_encoder_sc)
  add_test(NAME f28388d_sc_m6 COMMAND test_f28388d_sc_m6 WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/tests)
endif()
