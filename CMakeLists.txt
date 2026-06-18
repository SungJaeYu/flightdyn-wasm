cmake_minimum_required(VERSION 3.14)
project(flightdyn LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Header-only interface library.
add_library(flightdyn INTERFACE)
target_include_directories(flightdyn INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(flightdyn INTERFACE cxx_std_17)

# Warnings-as-zero policy for our own targets.
if(MSVC)
  set(FD_WARN /W4 /WX)
else()
  set(FD_WARN -Wall -Wextra -Wpedantic -Werror)
endif()

# Native validation example (no dependencies).
add_executable(validate examples/validate.cpp)
target_link_libraries(validate PRIVATE flightdyn)
target_compile_options(validate PRIVATE ${FD_WARN})

# Tests via GoogleTest (FetchContent).
option(FD_BUILD_TESTS "Build GoogleTest suite" ON)
if(FD_BUILD_TESTS)
  include(FetchContent)
  FetchContent_Declare(
    googletest
    URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.zip
  )
  set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(googletest)

  enable_testing()
  add_executable(test_flightdyn tests/test_flightdyn.cpp)
  target_link_libraries(test_flightdyn PRIVATE flightdyn GTest::gtest_main)
  # Our test file is warning-clean; gtest headers are not -Wpedantic safe everywhere.
  target_compile_options(test_flightdyn PRIVATE -Wall -Wextra)

  include(GoogleTest)
  gtest_discover_tests(test_flightdyn)
endif()
