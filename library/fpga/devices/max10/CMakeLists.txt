# library/fpga/devices/max10: Intel (Altera) MAX 10 family layer + device definitions.
#   dt_fpga_max10_core : plain C++ (device data, flash map, PLL, resource checker), no SystemC
#   max10_check        : command-line configuration checker (used by tools/check_max10_config.py)
#   dt_fpga_max10      : SystemC/TLM device model Max10Fpga + family blocks (needs SystemC)
# Device data: every */device.yaml is turned into C++ by tools/gen_device.py (python3 + PyYAML
# + jsonschema). A new device (10M50 ...) only adds its folder; see EXTENDING.md.
#   cmake -S library/fpga/devices/max10 -B build && cmake --build build -j && ctest --test-dir build
cmake_minimum_required(VERSION 3.16)
if(NOT TARGET dt_fpga_max10_core)
  project(dt_fpga_max10 CXX)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  enable_testing()
  find_package(Python3 REQUIRED COMPONENTS Interpreter)

  file(GLOB MAX10_DEVICE_YAMLS CONFIGURE_DEPENDS ${CMAKE_CURRENT_LIST_DIR}/*/device.yaml)
  set(MAX10_GEN ${CMAKE_BINARY_DIR}/gen/max10_devices.cpp)
  add_custom_command(OUTPUT ${MAX10_GEN}
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_LIST_DIR}/tools/gen_device.py ${MAX10_GEN} ${MAX10_DEVICE_YAMLS}
    DEPENDS ${MAX10_DEVICE_YAMLS} ${CMAKE_CURRENT_LIST_DIR}/tools/gen_device.py ${CMAKE_CURRENT_LIST_DIR}/device.schema.json
    COMMENT "max10: generating device data from device.yaml files")

  add_library(dt_fpga_max10_core src/device.cpp src/flash_map.cpp src/pll.cpp src/resources.cpp src/config.cpp ${MAX10_GEN})
  target_include_directories(dt_fpga_max10_core PUBLIC include)
  add_executable(max10_check tools/max10_check.cpp)
  target_link_libraries(max10_check dt_fpga_max10_core)
  add_executable(test_max10_core tests/test_max10_core.cpp)
  target_link_libraries(test_max10_core dt_fpga_max10_core)
  add_test(NAME max10_core COMMAND test_max10_core)
  add_test(NAME max10_check_example
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_LIST_DIR}/tools/check_max10_config.py --checker $<TARGET_FILE:max10_check>
            --expect ok ${CMAKE_CURRENT_LIST_DIR}/examples/f28379d_emif_10m16.yaml)
  add_test(NAME max10_check_oversized
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_LIST_DIR}/tools/check_max10_config.py --checker $<TARGET_FILE:max10_check>
            --expect fail ${CMAKE_CURRENT_LIST_DIR}/examples/oversized_10m16.yaml)
  # 10M50 (10m50/device.yaml): core test + board files (fits 10M50, same config refused on 10M16, oversized).
  add_executable(test_max10_10m50 tests/test_max10_10m50.cpp)
  target_link_libraries(test_max10_10m50 dt_fpga_max10_core)
  add_test(NAME max10_10m50_core COMMAND test_max10_10m50)
  add_test(NAME max10_check_10m50_example
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_LIST_DIR}/tools/check_max10_config.py --checker $<TARGET_FILE:max10_check>
            --expect ok ${CMAKE_CURRENT_LIST_DIR}/examples/f28379d_emif_10m50.yaml)
  add_test(NAME max10_check_10m50_on_10m16
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_LIST_DIR}/tools/check_max10_config.py --checker $<TARGET_FILE:max10_check>
            --expect fail ${CMAKE_CURRENT_LIST_DIR}/examples/f28379d_emif_10m50_on_10m16.yaml)
  add_test(NAME max10_check_10m50_oversized
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_LIST_DIR}/tools/check_max10_config.py --checker $<TARGET_FILE:max10_check>
            --expect fail ${CMAKE_CURRENT_LIST_DIR}/examples/oversized_10m50.yaml)
  add_test(NAME max10_manifests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_LIST_DIR}/../../../common/tools/validate_manifest.py
            ${CMAKE_CURRENT_LIST_DIR}/10m16/manifest.yaml
            ${CMAKE_CURRENT_LIST_DIR}/10m50/manifest.yaml
            ${CMAKE_CURRENT_LIST_DIR}/blocks/ip_avalon_pio/manifest.yaml
            ${CMAKE_CURRENT_LIST_DIR}/blocks/ip_avalon_uart/manifest.yaml
            ${CMAKE_CURRENT_LIST_DIR}/blocks/ip_max10_onchip_flash/manifest.yaml
            ${CMAKE_CURRENT_LIST_DIR}/blocks/ip_max10_onchip_flash_csr/manifest.yaml
            ${CMAKE_CURRENT_LIST_DIR}/blocks/ip_max10_adc_sequencer/manifest.yaml
            ${CMAKE_CURRENT_LIST_DIR}/blocks/ip_max10_adc_sample_store/manifest.yaml
            ${CMAKE_CURRENT_LIST_DIR}/blocks/ip_max10_dual_boot/manifest.yaml)

  # SystemC model: container (and dt_common) + EMIF16 bridge for the end-to-end example.
  if(NOT TARGET dt_fpga_emif16_core)
    add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../bridges/emif16 ${CMAKE_BINARY_DIR}/emif16)
  endif()
  if(TARGET dt_fpga_container)
    add_library(dt_fpga_max10 src/max10_fpga.cpp src/max10_block.cpp src/blk_flash.cpp src/blk_adc.cpp
                src/blk_dual_boot.cpp src/blk_pio.cpp src/blk_uart.cpp)
    target_link_libraries(dt_fpga_max10 PUBLIC dt_fpga_max10_core dt_fpga_container)
    add_executable(test_max10_sc tests/test_max10_sc.cpp)
    target_link_libraries(test_max10_sc dt_fpga_max10)
    add_test(NAME max10_sc COMMAND test_max10_sc)
    add_executable(test_max10_blocks tests/test_max10_blocks.cpp)
    target_link_libraries(test_max10_blocks dt_fpga_max10)
    add_test(NAME max10_blocks COMMAND test_max10_blocks)
    add_executable(test_max10_emif_example tests/test_max10_emif_example.cpp)
    target_link_libraries(test_max10_emif_example dt_fpga_max10 dt_fpga_emif16_sc)
    add_test(NAME max10_emif_example COMMAND test_max10_emif_example)
    add_executable(test_max10_10m50_sc tests/test_max10_10m50_sc.cpp)
    target_link_libraries(test_max10_10m50_sc dt_fpga_max10)
    add_test(NAME max10_10m50_sc COMMAND test_max10_10m50_sc)
  else()
    message(STATUS "max10: SystemC not found, only the core, checker and their tests are built")
  endif()
endif()
