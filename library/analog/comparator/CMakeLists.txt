cmake_minimum_required(VERSION 3.16)
project(dt_comparator CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(DT_LIB ${CMAKE_CURRENT_LIST_DIR}/../..)
add_subdirectory(${DT_LIB}/common ${CMAKE_BINARY_DIR}/dt_common)

# Core model: plain C++, no SystemC needed.
add_library(dt_comparator_core src/comparator_core.cpp)
target_include_directories(dt_comparator_core PUBLIC include ${DT_LIB}/common/include)

enable_testing()
add_executable(test_comparator_core tests/test_core.cpp)
target_include_directories(test_comparator_core PRIVATE tests)
target_link_libraries(test_comparator_core dt_comparator_core)
add_test(NAME comparator_core COMMAND test_comparator_core)

# SystemC component; the scenario shares the open-drain OUT wire with a board_parts button.
if(SYSTEMC_INCLUDE_DIR AND SYSTEMC_LIBRARY)
  add_library(dt_comparator_sc src/comparator_sc.cpp)
  target_link_libraries(dt_comparator_sc PUBLIC dt_comparator_core dt_common)
  set(DT_BP ${DT_LIB}/board_parts)
  add_executable(test_comparator_sc tests/test_sc.cpp ${DT_BP}/src/push_button.cpp)
  target_include_directories(test_comparator_sc PRIVATE tests ${DT_BP}/include)
  target_link_libraries(test_comparator_sc dt_comparator_sc)
  add_test(NAME comparator_sc COMMAND test_comparator_sc)
else()
  message(STATUS "SystemC not found: building only the core model and its tests")
endif()
