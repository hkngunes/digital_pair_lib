# library/fpga: FPGA container skeleton + CPU<->FPGA bridges. Builds everything and its tests:
#   cmake -S library/fpga -B build && cmake --build build -j && ctest --test-dir build
cmake_minimum_required(VERSION 3.16)
project(dt_fpga CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
enable_testing()
add_subdirectory(container ${CMAKE_BINARY_DIR}/container)
add_subdirectory(bridges/emif16 ${CMAKE_BINARY_DIR}/emif16)
# Intel MAX 10 family + devices (10M16 ...); see devices/max10/README.md
add_subdirectory(devices/max10 ${CMAKE_BINARY_DIR}/max10)
# Intel Cyclone V family + devices (5CEA7 ...); see devices/cyclone5/README.md
add_subdirectory(devices/cyclone5 ${CMAKE_BINARY_DIR}/cyclone5)
