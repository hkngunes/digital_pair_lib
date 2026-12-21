# library/soc/f28388d/cm - TMS320F28388D CM subsystem (plan step M4): Cortex-M4 without FPU
# (library/cpu/cortex_m4f), CM memory map, boot ROM model (CPU1TOCMIPCBOOTMODE), UART0 (the
# TM4C123 UART model) and the CM's view of the CPU1<->CM IPC. CPU1 + CM together: ../cpu1_cm.
cmake_minimum_required(VERSION 3.16)
project(dt_f28388d_cm CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(DT_LIB ${CMAKE_CURRENT_LIST_DIR}/../../..)
if(NOT TARGET dt_f28388d_shared)
  add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../shared ${CMAKE_BINARY_DIR}/f28388d_shared)
endif()

# Cortex-M4(F) core model, plain C++ (same sources as library/cpu/cortex_m4f/CMakeLists.txt;
# built here so that no SystemC part is pulled in).
if(NOT TARGET dt_cortex_m4f_core)
  set(M4 ${DT_LIB}/cpu/cortex_m4f)
  add_library(dt_cortex_m4f_core ${M4}/src/core.cpp ${M4}/src/thumb16.cpp ${M4}/src/thumb32.cpp
    ${M4}/src/exceptions.cpp ${M4}/src/scs.cpp ${M4}/src/fpu.cpp ${M4}/src/semihost.cpp)
  target_include_directories(dt_cortex_m4f_core PUBLIC ${M4}/include ${DT_LIB}/common/include)
  target_compile_options(dt_cortex_m4f_core PRIVATE -Wall -Wextra -Wno-unused-parameter)
  set_source_files_properties(${M4}/src/fpu.cpp PROPERTIES COMPILE_OPTIONS "-frounding-math;-fno-fast-math;-ffp-contract=off")
endif()
# TM4C123 UART core (the CM's UART0 is the same block) and image loader (ELF/hex/bin)
if(NOT TARGET dt_tm4c123_uart_core)
  add_library(dt_tm4c123_uart_core ${DT_LIB}/soc/tm4c123/uart/src/uart_core.cpp)
  target_include_directories(dt_tm4c123_uart_core PUBLIC ${DT_LIB}/soc/tm4c123/uart/include ${DT_LIB}/common/include)
endif()
if(NOT TARGET dt_f28388d_cm_image)
  add_library(dt_f28388d_cm_image ${DT_LIB}/soc/tm4c123/memory/src/image.cpp)
  target_include_directories(dt_f28388d_cm_image PUBLIC ${DT_LIB}/soc/tm4c123/memory/include ${DT_LIB}/common/include)
endif()

add_library(dt_f28388d_cm src/cm.cpp)
target_include_directories(dt_f28388d_cm PUBLIC include)
target_link_libraries(dt_f28388d_cm PUBLIC dt_f28388d_shared dt_cortex_m4f_core dt_tm4c123_uart_core dt_f28388d_cm_image)
target_compile_options(dt_f28388d_cm PRIVATE -Wall -Wextra -Wno-unused-parameter)

enable_testing()
add_executable(test_f28388d_cm tests/test_cm.cpp)
target_link_libraries(test_f28388d_cm dt_f28388d_cm)
add_test(NAME f28388d_cm COMMAND test_f28388d_cm WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/tests)
