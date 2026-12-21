cmake_minimum_required(VERSION 3.16)
project(dt_hot_swap CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(DT_LIB ${CMAKE_CURRENT_LIST_DIR}/../..)
add_subdirectory(${DT_LIB}/common ${CMAKE_BINARY_DIR}/dt_common)

# Core model: plain C++, no SystemC needed.
add_library(dt_hot_swap_core src/hot_swap_core.cpp)
target_include_directories(dt_hot_swap_core PUBLIC include ${DT_LIB}/common/include)

enable_testing()
add_executable(test_hot_swap_core tests/test_core.cpp)
target_include_directories(test_hot_swap_core PRIVATE tests)
target_link_libraries(test_hot_swap_core dt_hot_swap_core)
add_test(NAME hot_swap_core COMMAND test_hot_swap_core)

# SystemC component; the scenario drives EN with a board_parts button and reads PG/FLT wires.
if(SYSTEMC_INCLUDE_DIR AND SYSTEMC_LIBRARY)
  add_library(dt_hot_swap_sc src/hot_swap_sc.cpp)
  target_link_libraries(dt_hot_swap_sc PUBLIC dt_hot_swap_core dt_common)
  set(DT_BP ${DT_LIB}/board_parts)
  add_executable(test_hot_swap_sc tests/test_sc.cpp ${DT_BP}/src/push_button.cpp)
  target_include_directories(test_hot_swap_sc PRIVATE tests ${DT_BP}/include)
  target_link_libraries(test_hot_swap_sc dt_hot_swap_sc)
  add_test(NAME hot_swap_sc COMMAND test_hot_swap_sc)
else()
  message(STATUS "SystemC not found: building only the core model and its tests")
endif()
