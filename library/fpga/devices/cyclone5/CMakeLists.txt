# library/fpga/devices/cyclone5: Intel (Altera) Cyclone V family layer + device definitions.
#   dt_fpga_cyclone5_core : plain C++ (device data, bitstream format, JTAG TAP, resource checker), no SystemC
#   cv5_check, cv5_bitstream : command-line configuration checker and bitstream tool
#   dt_fpga_cyclone5      : SystemC/TLM device model Cyclone5Fpga + AsFlashShare (needs SystemC)
# Device data: every */device.yaml is turned into C++ by tools/gen_device.py (python3 + PyYAML +
# jsonschema). Resource estimates and soft IP blocks come from the MAX 10 layer (../max10).
#   cmake -S library/fpga -B build && cmake --build build -j && ctest --test-dir build -R cyclone5
cmake_minimum_required(VERSION 3.16)
if(NOT TARGET dt_fpga_cyclone5_core)
  project(dt_fpga_cyclone5 CXX)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  enable_testing()
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  if(NOT TARGET dt_fpga_max10_core)
    if(NOT TARGET dt_fpga_container)
      add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../container ${CMAKE_BINARY_DIR}/container)
    endif()
    add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../max10 ${CMAKE_BINARY_DIR}/max10)
  endif()

  file(GLOB CV5_DEVICE_YAMLS CONFIGURE_DEPENDS ${CMAKE_CURRENT_LIST_DIR}/*/device.yaml)
  set(CV5_GEN ${CMAKE_BINARY_DIR}/gen/cyclone5_devices.cpp)
  add_custom_command(OUTPUT ${CV5_GEN}
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_LIST_DIR}/tools/gen_device.py ${CV5_GEN} ${CV5_DEVICE_YAMLS}
    DEPENDS ${CV5_DEVICE_YAMLS} ${CMAKE_CURRENT_LIST_DIR}/tools/gen_device.py ${CMAKE_CURRENT_LIST_DIR}/device.schema.json
    COMMENT "cyclone5: generating device data from device.yaml files")

  add_library(dt_fpga_cyclone5_core src/device.cpp src/bitstream.cpp src/config.cpp src/jtag_tap.cpp ${CV5_GEN})
  target_include_directories(dt_fpga_cyclone5_core PUBLIC include)
  target_link_libraries(dt_fpga_cyclone5_core PUBLIC dt_fpga_max10_core)
  add_executable(cv5_check tools/cv5_check.cpp)
  target_link_libraries(cv5_check dt_fpga_cyclone5_core)
  add_executable(cv5_bitstream tools/cv5_bitstream.cpp)
  target_link_libraries(cv5_bitstream dt_fpga_cyclone5_core)
  add_executable(test_cyclone5_core tests/test_cv5_core.cpp)
  target_link_libraries(test_cyclone5_core dt_fpga_cyclone5_core)
  add_test(NAME cyclone5_core COMMAND test_cyclone5_core)
  foreach(ex IN ITEMS c2000_emif_5cefa7:ok two_images_5cefa7:ok oversized_5cefa7:fail max10_blocks_on_5cefa7:fail)
    string(REPLACE ":" ";" exl ${ex})
    list(GET exl 0 exname)
    list(GET exl 1 exexp)
    add_test(NAME cyclone5_check_${exname}
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_LIST_DIR}/tools/check_cyclone5_config.py --checker $<TARGET_FILE:cv5_check>
              --expect ${exexp} ${CMAKE_CURRENT_LIST_DIR}/examples/${exname}.yaml)
  endforeach()
  add_test(NAME cyclone5_bitstream_tool
    COMMAND ${CMAKE_COMMAND} -DTOOL=$<TARGET_FILE:cv5_bitstream> -DOUT=${CMAKE_CURRENT_BINARY_DIR}/cv5_img1.bin
            -P ${CMAKE_CURRENT_LIST_DIR}/tests/bitstream_tool.cmake)
  add_test(NAME cyclone5_manifests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_LIST_DIR}/../../../common/tools/validate_manifest.py
            ${CMAKE_CURRENT_LIST_DIR}/5cea7/manifest.yaml ${CMAKE_CURRENT_LIST_DIR}/as_flash_share/manifest.yaml)

  if(TARGET dt_fpga_max10)
    add_library(dt_fpga_cyclone5 src/cyclone5_fpga.cpp src/as_flash_share.cpp)
    target_link_libraries(dt_fpga_cyclone5 PUBLIC dt_fpga_cyclone5_core dt_fpga_max10)
    add_executable(test_cyclone5_sc tests/test_cv5_sc.cpp)
    target_link_libraries(test_cyclone5_sc dt_fpga_cyclone5)
    add_test(NAME cyclone5_sc COMMAND test_cyclone5_sc)
  else()
    message(STATUS "cyclone5: SystemC not found, only the core, tools and their tests are built")
  endif()
endif()
