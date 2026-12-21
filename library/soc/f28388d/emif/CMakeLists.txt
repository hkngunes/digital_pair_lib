cmake_minimum_required(VERSION 3.16)
project(dt_f28388d_emif CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(DT_LIB ${CMAKE_CURRENT_LIST_DIR}/../../..)

if(NOT TARGET dt_common)
  add_subdirectory(${DT_LIB}/common ${CMAKE_BINARY_DIR}/dt_common)
endif()

# EMIF1/EMIF2 controller + EMIFxCONFIG: plain C++ dt::soc::c2000::Peripheral objects.
# The async CS_CR / WCCR facts are shared with the EMIF16 FPGA bridge (header only).
add_library(dt_f28388d_emif src/emif.cpp)
target_include_directories(dt_f28388d_emif PUBLIC include ${CMAKE_CURRENT_LIST_DIR}/../common/include
                           ${DT_LIB}/soc/c2000_common/include ${DT_LIB}/fpga/bridges/emif16/include
                           ${DT_LIB}/common/include)

enable_testing()
add_executable(test_f28388d_emif tests/test_emif.cpp)
target_include_directories(test_f28388d_emif PRIVATE tests)
target_link_libraries(test_f28388d_emif dt_f28388d_emif)
add_test(NAME f28388d_emif COMMAND test_f28388d_emif)

# Optional: TI C2000Ware f2838x driverlib emif.h (inline functions, unchanged) against the
# model. cmake -DDT_C2000WARE_DIR=/path/to/c2000ware-core-sdk
set(DT_C2000WARE_DIR "" CACHE PATH "C2000Ware root for the driverlib conformance tests")
if(DT_C2000WARE_DIR)
  set(_dl ${DT_C2000WARE_DIR}/driverlib/f2838x/driverlib)
  set(_dst ${CMAKE_BINARY_DIR}/c2kw_emif)
  file(COPY ${_dl}/emif.h DESTINATION ${_dst})
  file(COPY ${_dl}/inc/hw_emif.h ${_dl}/inc/hw_memcfg.h ${_dl}/inc/hw_memmap.h ${_dl}/inc/hw_sysctl.h
       DESTINATION ${_dst}/inc)
  file(COPY ${CMAKE_CURRENT_LIST_DIR}/../common/tests/c2kw_shim/ DESTINATION ${_dst})
  add_executable(test_f28388d_emif_driverlib tests/test_driverlib.cpp)
  target_include_directories(test_f28388d_emif_driverlib BEFORE PRIVATE ${_dst} tests
                             ${CMAKE_CURRENT_LIST_DIR}/../common/tests)
  # driverlib headers are guarded by __TMS320C28XX__ (DEBUG turns ASSERT on).
  target_compile_definitions(test_f28388d_emif_driverlib PRIVATE __TMS320C28XX__ DEBUG)
  target_link_libraries(test_f28388d_emif_driverlib dt_f28388d_emif)
  add_test(NAME f28388d_emif_driverlib COMMAND test_f28388d_emif_driverlib)
endif()
