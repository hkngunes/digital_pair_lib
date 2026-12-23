# library/soc/f28388d/cpu2 - TMS320F28388D CPU2 subsystem (plan step M3): memory map, local
# peripherals (PIE, CPU timers, watchdog, MEMCFG), shared GS/message RAMs and IPC with CPU1,
# boot ROM model (CPU1TOCPU2IPCBOOTMODE). CPU1 and CPU2 together: ../c28x_dual.
cmake_minimum_required(VERSION 3.16)
project(dt_f28388d_cpu2 CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(NOT TARGET dt_f28388d_shared)
  add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../shared ${CMAKE_BINARY_DIR}/f28388d_shared)
endif()
if(NOT TARGET dt_f28388d_emif)
  add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../emif ${CMAKE_BINARY_DIR}/f28388d_emif)
endif()

add_library(dt_f28388d_cpu2 src/cpu2.cpp)
target_include_directories(dt_f28388d_cpu2 PUBLIC include)
target_link_libraries(dt_f28388d_cpu2 PUBLIC dt_f28388d_shared dt_f28388d_emif)
target_compile_options(dt_f28388d_cpu2 PRIVATE -Wall -Wextra -Wno-unused-parameter)
