# library/soc/f28388d/shared - what the F28388D's two C28x cores share: GS RAM and its owner
# selection, the CPU1<->CPU2 message RAMs, the IPC channel and its C28x bus view (plan step M3).
cmake_minimum_required(VERSION 3.16)
project(dt_f28388d_shared CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(NOT TARGET dt_c2000_common)
  add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../c2000_common ${CMAKE_BINARY_DIR}/c2000_common)
endif()

add_library(dt_f28388d_shared src/ipc.cpp)
target_include_directories(dt_f28388d_shared PUBLIC include)
target_link_libraries(dt_f28388d_shared PUBLIC dt_c2000_common)
target_compile_options(dt_f28388d_shared PRIVATE -Wall -Wextra -Wno-unused-parameter)
