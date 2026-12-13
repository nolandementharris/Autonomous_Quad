cmake_minimum_required(VERSION 3.16)
project(autonomous_quad CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(QUAD_BUILD_TESTS "Build host-side unit tests" ON)

# --- Dependencies (declared before our warning flags so they don't apply to them) ---
if(QUAD_BUILD_TESTS)
  include(FetchContent)
  FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG        v1.18.0        # pin to a release; check GitHub for the latest tag
    GIT_SHALLOW    TRUE
  )
  # On Windows, use the same C runtime as the rest of the project
  set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
  set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(googletest)
endif()

# --- Our warning flags ---
if(MSVC)
  add_compile_options(/W4 /permissive-)
else()
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# --- Core Directories ---
add_subdirectory(core)

# --- Tests ---
if(QUAD_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
