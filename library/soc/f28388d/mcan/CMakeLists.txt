cmake_minimum_required(VERSION 3.16)
project(dt_f28388d_mcan CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(DT_LIB ${CMAKE_CURRENT_LIST_DIR}/../../..)

if(NOT TARGET dt_common)
  add_subdirectory(${DT_LIB}/common ${CMAKE_BINARY_DIR}/dt_common)
endif()
# Generic frame-level CAN link (dt::can), shared with the TM4C123 CAN model.
if(NOT TARGET dt_can_link)
  add_library(dt_can_link ${DT_LIB}/soc/tm4c123/can/src/can_bus_core.cpp)
  target_include_directories(dt_can_link PUBLIC ${DT_LIB}/soc/tm4c123/can/include ${DT_LIB}/common/include)
endif()

# M_CAN core: plain C++, usable as a dt::soc::c2000::Peripheral through BytePeripheralFrame.
add_library(dt_f28388d_mcan src/mcan_core.cpp)
target_include_directories(dt_f28388d_mcan PUBLIC include ${CMAKE_CURRENT_LIST_DIR}/../common/include
                           ${DT_LIB}/soc/c2000_common/include)
target_link_libraries(dt_f28388d_mcan PUBLIC dt_can_link)

enable_testing()
add_executable(test_f28388d_mcan tests/test_core.cpp)
target_include_directories(test_f28388d_mcan PRIVATE tests)
target_link_libraries(test_f28388d_mcan dt_f28388d_mcan)
add_test(NAME f28388d_mcan COMMAND test_f28388d_mcan)

# Optional: TI C2000Ware f2838x driverlib mcan.c compiled for the host and run against
# the model. cmake -DDT_C2000WARE_DIR=/path/to/c2000ware-core-sdk
set(DT_C2000WARE_DIR "" CACHE PATH "C2000Ware root for the driverlib conformance tests")
if(DT_C2000WARE_DIR)
  set(_dl ${DT_C2000WARE_DIR}/driverlib/f2838x/driverlib)
  set(_dst ${CMAKE_BINARY_DIR}/c2kw_mcan)
  # Copy the TI sources next to our shim headers (mcan.h includes "inc/hw_types_mcan.h").
  file(COPY ${_dl}/mcan.c ${_dl}/mcan.h DESTINATION ${_dst})
  file(COPY ${_dl}/inc/hw_mcanss.h ${_dl}/inc/hw_memmap.h ${_dl}/inc/hw_sysctl.h ${_dl}/inc/stw_types.h
            ${_dl}/inc/stw_dataTypes.h DESTINATION ${_dst}/inc)
  file(COPY ${CMAKE_CURRENT_LIST_DIR}/../common/tests/c2kw_shim/ DESTINATION ${_dst})
  set_source_files_properties(${_dst}/mcan.c PROPERTIES LANGUAGE CXX)
  add_executable(test_f28388d_mcan_driverlib tests/test_driverlib.cpp ${_dst}/mcan.c)
  target_include_directories(test_f28388d_mcan_driverlib BEFORE PRIVATE ${_dst} tests
                             ${CMAKE_CURRENT_LIST_DIR}/../common/tests)
  # driverlib headers are guarded by __TMS320C28XX__ (DEBUG turns ASSERT on).
  target_compile_definitions(test_f28388d_mcan_driverlib PRIVATE __TMS320C28XX__ DEBUG)
  target_link_libraries(test_f28388d_mcan_driverlib dt_f28388d_mcan)
  add_test(NAME f28388d_mcan_driverlib COMMAND test_f28388d_mcan_driverlib)
endif()
