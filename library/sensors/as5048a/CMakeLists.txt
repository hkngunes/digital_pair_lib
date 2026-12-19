cmake_minimum_required(VERSION 3.16)
project(dt_as5048a CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Core model: plain C++, no SystemC needed.
add_library(dt_as5048a_core src/as5048a_core.cpp src/angle_stimulus.cpp)
target_include_directories(dt_as5048a_core PUBLIC include)

enable_testing()
add_executable(test_as5048a_core tests/test_core.cpp)
target_include_directories(test_as5048a_core PRIVATE tests)
target_link_libraries(test_as5048a_core dt_as5048a_core)
add_test(NAME as5048a_core COMMAND test_as5048a_core)

# SystemC/TLM component: built only when SystemC is found.
find_path(SYSTEMC_INCLUDE_DIR systemc HINTS $ENV{SYSTEMC_HOME}/include)
find_library(SYSTEMC_LIBRARY systemc HINTS $ENV{SYSTEMC_HOME}/lib $ENV{SYSTEMC_HOME}/lib-linux64)
if(SYSTEMC_INCLUDE_DIR AND SYSTEMC_LIBRARY)
  add_library(dt_as5048a_sc src/as5048a_sc.cpp)
  target_include_directories(dt_as5048a_sc PUBLIC include ${SYSTEMC_INCLUDE_DIR})
  target_link_libraries(dt_as5048a_sc PUBLIC dt_as5048a_core ${SYSTEMC_LIBRARY})
  add_executable(test_as5048a_sc tests/test_sc.cpp)
  target_include_directories(test_as5048a_sc PRIVATE tests)
  target_link_libraries(test_as5048a_sc dt_as5048a_sc)
  add_test(NAME as5048a_sc COMMAND test_as5048a_sc)
else()
  message(STATUS "SystemC not found: building only the core model and its tests")
endif()
