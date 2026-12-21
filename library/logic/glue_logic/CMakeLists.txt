cmake_minimum_required(VERSION 3.16)
project(dt_glue_logic CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(DT_LIB ${CMAKE_CURRENT_LIST_DIR}/../..)
add_subdirectory(${DT_LIB}/common ${CMAKE_BINARY_DIR}/dt_common)

# Core model: plain C++, no SystemC needed.
add_library(dt_glue_logic_core src/glue_core.cpp)
target_include_directories(dt_glue_logic_core PUBLIC include ${DT_LIB}/common/include)

enable_testing()
add_executable(test_glue_logic_core tests/test_core.cpp)
target_include_directories(test_glue_logic_core PRIVATE tests)
target_link_libraries(test_glue_logic_core dt_glue_logic_core)
add_test(NAME glue_logic_core COMMAND test_glue_logic_core)

# SystemC component and the board scenario test.
if(SYSTEMC_INCLUDE_DIR AND SYSTEMC_LIBRARY)
  add_library(dt_glue_logic_sc src/glue_sc.cpp)
  target_link_libraries(dt_glue_logic_sc PUBLIC dt_glue_logic_core dt_common)
  add_executable(test_glue_logic_sc tests/test_sc.cpp)
  target_include_directories(test_glue_logic_sc PRIVATE tests)
  target_link_libraries(test_glue_logic_sc dt_glue_logic_sc)
  add_test(NAME glue_logic_sc COMMAND test_glue_logic_sc)
else()
  message(STATUS "SystemC not found: building only the core model and its tests")
endif()
