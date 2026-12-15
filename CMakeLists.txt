cmake_minimum_required(VERSION 3.16)
project(cia402_drive_control VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(CIA402_BUILD_TESTS "Build the unit tests" ON)
option(CIA402_BUILD_EXAMPLES "Build the examples" ON)
option(CIA402_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)

add_library(cia402
  src/cia402.cpp
  src/axis.cpp
  src/simulated_drive.cpp
  src/process_image_io.cpp
  src/cyclic_loop.cpp
)
target_include_directories(cia402 PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_options(cia402 PRIVATE -Wall -Wextra -Wpedantic -Wconversion)
if(CIA402_WARNINGS_AS_ERRORS)
  target_compile_options(cia402 PRIVATE -Werror)
endif()
find_package(Threads REQUIRED)
target_link_libraries(cia402 PUBLIC Threads::Threads)

if(CIA402_BUILD_EXAMPLES)
  foreach(example csp_multi_axis pp_fault_recovery)
    add_executable(${example} examples/${example}.cpp)
    target_link_libraries(${example} PRIVATE cia402)
    target_compile_options(${example} PRIVATE -Wall -Wextra -Wpedantic)
  endforeach()
endif()

if(CIA402_BUILD_TESTS)
  include(FetchContent)
  FetchContent_Declare(
    googletest
    URL https://github.com/google/googletest/archive/refs/tags/v1.15.2.tar.gz
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
  )
  set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(googletest)

  enable_testing()
  add_executable(cia402_tests
    tests/test_state_machine.cpp
    tests/test_axis.cpp
    tests/test_process_image_and_loop.cpp
  )
  target_link_libraries(cia402_tests PRIVATE cia402 GTest::gtest_main)
  include(GoogleTest)
  gtest_discover_tests(cia402_tests)
endif()
