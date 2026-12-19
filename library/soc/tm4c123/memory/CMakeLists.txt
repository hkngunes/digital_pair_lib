cmake_minimum_required(VERSION 3.16)
project(dt_tm4c123_memory CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(DT_COMMON_DIR ${CMAKE_CURRENT_LIST_DIR}/../../../common)

# Core model: plain C++ (uses only the header-only observability part of library/common).
add_library(dt_tm4c123_memory_core
  src/backing_store.cpp src/flash.cpp src/eeprom.cpp src/rom.cpp src/image.cpp src/flash_dir.cpp)
target_include_directories(dt_tm4c123_memory_core PUBLIC include ${DT_COMMON_DIR}/include)

enable_testing()
add_executable(test_tm4c123_memory_core tests/test_core.cpp)
target_include_directories(test_tm4c123_memory_core PRIVATE tests)
target_link_libraries(test_tm4c123_memory_core dt_tm4c123_memory_core)
target_compile_definitions(test_tm4c123_memory_core PRIVATE DT_TEST_DATA="${CMAKE_CURRENT_LIST_DIR}/tests/data")
add_test(NAME tm4c123_memory_core COMMAND test_tm4c123_memory_core)

add_executable(tm4c123_imginfo tools/imginfo.cpp)
target_link_libraries(tm4c123_imginfo dt_tm4c123_memory_core)

# SystemC/TLM component.
add_subdirectory(${DT_COMMON_DIR} ${CMAKE_BINARY_DIR}/dt_common)
find_path(SYSTEMC_INCLUDE_DIR systemc HINTS $ENV{SYSTEMC_HOME}/include)
find_library(SYSTEMC_LIBRARY systemc HINTS $ENV{SYSTEMC_HOME}/lib $ENV{SYSTEMC_HOME}/lib-linux64)
if(SYSTEMC_INCLUDE_DIR AND SYSTEMC_LIBRARY)
  add_library(dt_tm4c123_memory src/tm4c123_memory_sc.cpp)
  target_link_libraries(dt_tm4c123_memory PUBLIC dt_tm4c123_memory_core dt_common)
  add_executable(test_tm4c123_memory_sc tests/test_sc.cpp)
  target_include_directories(test_tm4c123_memory_sc PRIVATE tests)
  target_link_libraries(test_tm4c123_memory_sc dt_tm4c123_memory)
  target_compile_definitions(test_tm4c123_memory_sc PRIVATE DT_TEST_DATA="${CMAKE_CURRENT_LIST_DIR}/tests/data")
  add_test(NAME tm4c123_memory_sc COMMAND test_tm4c123_memory_sc)
else()
  message(STATUS "SystemC not found: building only the core model and its tests")
endif()
