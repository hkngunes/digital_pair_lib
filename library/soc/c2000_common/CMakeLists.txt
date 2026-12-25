# library/soc/c2000_common - shared C2000 (C28x) device layer: CPU bus, frame table, flash
# folder, boot ROM frame, time loop (DeviceBase), PIE, CPU timers, SCI, watchdog, GPIO,
# image loader (TI ELF/COFF, hex2000). Used by soc/f28379d (and later soc/f28388d).
cmake_minimum_required(VERSION 3.16)
project(dt_c2000_common CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(NOT TARGET dt_c28x_core)
  add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../cpu/c28x ${CMAKE_BINARY_DIR}/c28x)
endif()

add_library(dt_c2000_common src/peripherals.cpp src/gpio.cpp src/loader.cpp src/device_base.cpp
            src/epwm.cpp src/adc.cpp src/eqep.cpp src/cmpss.cpp src/control.cpp
            src/i2c.cpp src/spi.cpp src/xint.cpp)
target_include_directories(dt_c2000_common PUBLIC include)
target_link_libraries(dt_c2000_common PUBLIC dt_c28x_core)
target_compile_options(dt_c2000_common PRIVATE -Wall -Wextra -Wno-unused-parameter)

# Code listing of a C28x program file for the debugger window (library/monitor)
add_executable(c28x_list tools/c28x_list.cpp)
target_link_libraries(c28x_list dt_c2000_common)

enable_testing()
add_executable(test_c2000_common tests/test_common.cpp)
target_link_libraries(test_c2000_common dt_c2000_common)
add_test(NAME c2000_common COMMAND test_c2000_common)

# Control peripherals (plan step M6): ePWM, ADC, eQEP, CMPSS and their connections.
add_executable(test_c2000_control tests/test_control.cpp)
target_link_libraries(test_c2000_control dt_c2000_common)
add_test(NAME c2000_control COMMAND test_c2000_control)

# External interrupts XINT1-5 behind the input X-BAR
add_executable(test_c2000_xint tests/test_xint.cpp)
target_link_libraries(test_c2000_xint dt_c2000_common)
add_test(NAME c2000_xint COMMAND test_c2000_xint)

# I2C and SPI modules (plan step M8)
add_executable(test_c2000_i2c_spi tests/test_i2c_spi.cpp)
target_link_libraries(test_c2000_i2c_spi dt_c2000_common)
add_test(NAME c2000_i2c_spi COMMAND test_c2000_i2c_spi)

# Optional: TI C2000Ware f2838x driverlib epwm/adc/eqep/cmpss/xbar compiled for the host and run
# against the control peripherals. cmake -DDT_C2000WARE_DIR=/path/to/c2000ware-core-sdk
set(DT_C2000WARE_DIR "" CACHE PATH "C2000Ware root for the driverlib conformance tests")
if(DT_C2000WARE_DIR)
  set(_dl ${DT_C2000WARE_DIR}/driverlib/f2838x/driverlib)
  set(_dst ${CMAKE_BINARY_DIR}/c2kw_control)
  set(_shim ${CMAKE_CURRENT_LIST_DIR}/../f28388d/common)
  set(_src "")
  foreach(m epwm adc eqep cmpss xbar)
    file(COPY ${_dl}/${m}.c ${_dl}/${m}.h DESTINATION ${_dst})
    set_source_files_properties(${_dst}/${m}.c PROPERTIES LANGUAGE CXX)
    list(APPEND _src ${_dst}/${m}.c)
  endforeach()
  foreach(h hw_epwm hw_adc hw_eqep hw_cmpss hw_epwmxbar hw_inputxbar hw_xbar hw_outputxbar hw_clbxbar
            hw_memmap hw_sysctl hw_asysctl)
    file(COPY ${_dl}/inc/${h}.h DESTINATION ${_dst}/inc)
  endforeach()
  # the shim headers (cpu.h, debug.h, sysctl.h, inc/hw_types.h) replace the C28x specifics
  file(COPY ${_shim}/tests/c2kw_shim/ DESTINATION ${_dst})
  add_executable(test_c2000_control_driverlib tests/test_control_driverlib.cpp ${_src})
  target_include_directories(test_c2000_control_driverlib BEFORE PRIVATE ${_dst} ${_shim}/tests ${_shim}/include)
  target_compile_definitions(test_c2000_control_driverlib PRIVATE __TMS320C28XX__ DEBUG)
  target_compile_options(test_c2000_control_driverlib PRIVATE -w)
  target_link_libraries(test_c2000_control_driverlib dt_c2000_common)
  add_test(NAME c2000_control_driverlib COMMAND test_c2000_control_driverlib)

  # I2C and SPI (M8): driverlib i2c.c and spi.c against the models
  set(_dst2 ${CMAKE_BINARY_DIR}/c2kw_i2c_spi)
  set(_src2 "")
  foreach(m i2c spi)
    file(COPY ${_dl}/${m}.c ${_dl}/${m}.h DESTINATION ${_dst2})
    set_source_files_properties(${_dst2}/${m}.c PROPERTIES LANGUAGE CXX)
    list(APPEND _src2 ${_dst2}/${m}.c)
  endforeach()
  foreach(h hw_i2c hw_spi hw_memmap hw_sysctl)
    file(COPY ${_dl}/inc/${h}.h DESTINATION ${_dst2}/inc)
  endforeach()
  if(EXISTS ${_dl}/hw_reg_inclusive_terminology.h)
    file(COPY ${_dl}/hw_reg_inclusive_terminology.h DESTINATION ${_dst2})
  endif()
  file(COPY ${_shim}/tests/c2kw_shim/ DESTINATION ${_dst2})
  add_executable(test_c2000_i2c_spi_driverlib tests/test_i2c_spi_driverlib.cpp ${_src2})
  target_include_directories(test_c2000_i2c_spi_driverlib BEFORE PRIVATE ${_dst2} ${_shim}/tests ${_shim}/include)
  target_compile_definitions(test_c2000_i2c_spi_driverlib PRIVATE __TMS320C28XX__ DEBUG)
  target_compile_options(test_c2000_i2c_spi_driverlib PRIVATE -w)
  target_link_libraries(test_c2000_i2c_spi_driverlib dt_c2000_common)
  add_test(NAME c2000_i2c_spi_driverlib COMMAND test_c2000_i2c_spi_driverlib)
endif()
