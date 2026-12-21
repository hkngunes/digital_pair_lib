# library/sim: dt_board_sim, the board-level simulator (board YAML + flash folder -> running twin).
# Builds every model it can instantiate straight from the unit source folders (no per-unit
# add_subdirectory, so the unit CMake files stay untouched).
cmake_minimum_required(VERSION 3.16)
project(dt_sim CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

get_filename_component(DT_LIB ${CMAKE_CURRENT_LIST_DIR}/.. ABSOLUTE)
find_path(SYSTEMC_INCLUDE_DIR systemc HINTS $ENV{SYSTEMC_HOME}/include)
find_library(SYSTEMC_LIBRARY systemc HINTS $ENV{SYSTEMC_HOME}/lib $ENV{SYSTEMC_HOME}/lib-linux64)
find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)
if(NOT SYSTEMC_INCLUDE_DIR OR NOT SYSTEMC_LIBRARY)
  message(FATAL_ERROR "SystemC not found (sudo apt install libsystemc-dev, or set SYSTEMC_HOME)")
endif()

set(DT_UNITS
  cpu/cortex_m4f board_parts sensors/quadrature_encoder sensors/tmp100
  timers/ltc6993 supervisors/tps3808 analog/comparator power/hot_swap clocks/oscillator logic/glue_logic interfaces/rs485
  soc/tm4c123/memory soc/tm4c123/sysctl soc/tm4c123/gpio soc/tm4c123/uart soc/tm4c123/timer
  soc/tm4c123/watchdog soc/tm4c123/adc soc/tm4c123/ssi soc/tm4c123/i2c soc/tm4c123/pwm
  soc/tm4c123/qei soc/tm4c123/udma soc/tm4c123/hibernation soc/tm4c123/can)
# USB joins once its unit is finished (its README is the thread's "done" marker).
if(EXISTS ${DT_LIB}/soc/tm4c123/usb/README.md AND EXISTS ${DT_LIB}/soc/tm4c123/usb/src/usb_sc.cpp)
  list(APPEND DT_UNITS soc/tm4c123/usb)
  set(DT_SIM_HAVE_USB ON)
endif()

set(DT_MODEL_SRC "")
set(DT_MODEL_INC ${DT_LIB}/common/include)
foreach(u ${DT_UNITS})
  file(GLOB s ${DT_LIB}/${u}/src/*.cpp)
  list(APPEND DT_MODEL_SRC ${s})
  list(APPEND DT_MODEL_INC ${DT_LIB}/${u}/include)
endforeach()

add_library(dt_models STATIC ${DT_MODEL_SRC})
target_include_directories(dt_models PUBLIC ${DT_MODEL_INC} ${SYSTEMC_INCLUDE_DIR})
target_link_libraries(dt_models PUBLIC ${SYSTEMC_LIBRARY} Threads::Threads)
target_compile_options(dt_models PRIVATE -Wno-unused-parameter)
set_source_files_properties(${DT_LIB}/cpu/cortex_m4f/src/fpu.cpp PROPERTIES
  COMPILE_OPTIONS "-frounding-math;-fno-fast-math;-ffp-contract=off")

add_library(dt_sim STATIC src/manifest.cpp src/board.cpp src/factories.cpp)
target_include_directories(dt_sim PUBLIC include)
target_link_libraries(dt_sim PUBLIC dt_models yaml-cpp)
target_compile_options(dt_sim PRIVATE -Wall -Wextra -Wno-unused-parameter)
if(DT_SIM_HAVE_USB)
  target_compile_definitions(dt_sim PRIVATE DT_SIM_HAVE_USB=1)
endif()

# Live monitoring (library/monitor): core + the probes each unit keeps in <unit>/monitor/*.cpp.
# Probes register themselves with static objects, so they are linked as objects, not a library.
set(DT_MON_PROBES "")
foreach(u ${DT_UNITS})
  file(GLOB p ${DT_LIB}/${u}/monitor/*.cpp ${DT_LIB}/${u}/*/monitor/*.cpp)
  list(APPEND DT_MON_PROBES ${p})
endforeach()
add_library(dt_monitor STATIC ${DT_LIB}/monitor/src/shm.cpp ${DT_LIB}/monitor/src/monitor.cpp ${DT_LIB}/monitor/src/probes.cpp)
target_include_directories(dt_monitor PUBLIC ${DT_LIB}/monitor/include)
target_link_libraries(dt_monitor PUBLIC dt_sim)
target_compile_options(dt_monitor PRIVATE -Wall -Wextra -Wno-unused-parameter)
if(WIN32)
  target_compile_definitions(dt_monitor PRIVATE WIN32_LEAN_AND_MEAN NOMINMAX)
endif()

add_executable(dt_board_sim tools/dt_board_sim.cpp ${DT_MON_PROBES})
target_link_libraries(dt_board_sim dt_monitor dt_sim)
target_compile_definitions(dt_board_sim PRIVATE DT_LIBRARY_DIR="${DT_LIB}")

enable_testing()
add_executable(test_sim tests/test_sim.cpp)
target_link_libraries(test_sim dt_sim)
target_compile_definitions(test_sim PRIVATE DT_LIBRARY_DIR="${DT_LIB}")
add_test(NAME sim COMMAND test_sim)
# Live monitoring integration test (demo firmware, shared memory, commands); needs Python 3.
find_package(Python3 COMPONENTS Interpreter)
if(Python3_FOUND)
  add_test(NAME monitor COMMAND ${Python3_EXECUTABLE} ${DT_LIB}/monitor/tests/test_monitor.py --sim $<TARGET_FILE:dt_board_sim>)
endif()
