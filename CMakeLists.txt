# ##############################################################################
# Copyright (c) 2026 Jahan Addison
#
# License: MIT
#
# See the LICENSE file in the project root for the full text.
# ##############################################################################

cmake_minimum_required(VERSION 3.16...3.29)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_BINARY_DIR)
  message(
    FATAL_ERROR
      "Do not build in-source. Please remove CMakeCache.txt and the CMakeFiles/ directory. Then build out-of-source."
  )
endif()

project(
  mote
  VERSION 0.2.0
  LANGUAGES CXX)

# ##############################################################################
# Library
# ##############################################################################

add_library(mote INTERFACE)
add_library(mote::mote ALIAS mote)

target_include_directories(
  mote INTERFACE $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>)

target_compile_features(mote INTERFACE cxx_std_17)

# MSVC needs /permissive- for `and`, `or`, and `not` in C++17.
target_compile_options(mote INTERFACE $<$<CXX_COMPILER_ID:MSVC>:/permissive->)

# The examples, tests, warnings, and tooling below are only for development. A
# project that adds Mote with CPM or add_subdirectory stops here.
if(NOT CMAKE_SOURCE_DIR STREQUAL PROJECT_SOURCE_DIR)
  return()
endif()

set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# ##############################################################################
# Dependencies
# ##############################################################################

include(cmake/CPM.cmake)

cpmaddpackage("gh:StableCoder/cmake-scripts#24.04.1")
cpmaddpackage("gh:doctest/doctest@2.5.3")

include(${cmake-scripts_SOURCE_DIR}/tools.cmake)

# ##############################################################################
# Build Options
# ##############################################################################

if(MSVC)
  set(CMAKE_CXX_FLAGS
      "${CMAKE_CXX_FLAGS} /Zc:__cplusplus /utf-8 /DEBUG /D_CRT_SECURE_NO_DEPRECATE /W4 /WX"
  )
else()
  if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    set(CMAKE_CXX_FLAGS
        "${CMAKE_CXX_FLAGS} -g -Wall -Wextra -Werror -Wpedantic -DDEBUG")
  else()
    set(CMAKE_CXX_FLAGS
        "${CMAKE_CXX_FLAGS} -Wall -Wextra -Werror -Wpedantic -O2 -march=native")
  endif()
endif()

# ##############################################################################
# Sanitizers
# ##############################################################################

# Enable sanitizer with `-DUSE_SANITIZER=<VALUE>` argument to CMake Address,
# Memory, MemoryWithOrigins, Undefined, Thread, Leak, 'Address;Undefined'
if(USE_SANITIZER)
  include(${cmake-scripts_SOURCE_DIR}/sanitizers.cmake)
endif()

# ##############################################################################
# Include-what-you-use https://include-what-you-use.org/
# ##############################################################################

if(IWYU)
  find_program(IWYU_EXECUTABLE include-what-you-use)
  if(IWYU_EXECUTABLE)
    if(APPLE)
      set(CMAKE_CXX_INCLUDE_WHAT_YOU_USE
          "${IWYU_EXECUTABLE};;-isysroot $(xcrun --sdk macosx --show-sdk-path)")
    else()
      set(CMAKE_CXX_INCLUDE_WHAT_YOU_USE "${IWYU_EXECUTABLE};;")
    endif()
    message(STATUS "IWYU enabled for C++ targets.")
  else()
    message(
      WARNING "Include-What-You-Use executable not found. IWYU will not be run."
    )
  endif()
endif()

# ##############################################################################
# clang-tidy (cmake --build build --target tidy)
# ##############################################################################

# The `tidy` target runs on the sources that match this regex. The library has
# no sources, so its headers are checked through the examples and tests.
set(CLANG_TIDY_REGEX
    "^${CMAKE_CURRENT_SOURCE_DIR}/(examples|test)/.*\\.cc$"
    CACHE STRING "run-clang-tidy file filter regex")

find_program(CLANG_TIDY_EXECUTABLE clang-tidy)
find_program(RUN_CLANG_TIDY_EXECUTABLE NAMES run-clang-tidy run-clang-tidy.py)
if(CLANG_TIDY_EXECUTABLE AND RUN_CLANG_TIDY_EXECUTABLE)
  include(ProcessorCount)
  ProcessorCount(NPROC)
  set(TIDY_COMPILE_COMMANDS_DIR ${CMAKE_BINARY_DIR}/tidy)
  add_custom_target(
    tidy
    COMMAND ${CMAKE_COMMAND} -E make_directory ${TIDY_COMPILE_COMMANDS_DIR}
    COMMAND
      ${CMAKE_COMMAND}
      -DSOURCE_COMPILE_COMMANDS=${CMAKE_BINARY_DIR}/compile_commands.json
      -DOUTPUT_COMPILE_COMMANDS=${TIDY_COMPILE_COMMANDS_DIR}/compile_commands.json
      -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/dedup_compile_commands.cmake
    COMMAND ${RUN_CLANG_TIDY_EXECUTABLE} -p ${TIDY_COMPILE_COMMANDS_DIR} -j
            ${NPROC} -warnings-as-errors=* "${CLANG_TIDY_REGEX}"
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    COMMENT "Running clang-tidy over ${PROJECT_NAME}"
    VERBATIM)
else()
  message(
    STATUS "clang-tidy or run-clang-tidy not found: `tidy` target unavailable.")
endif()

# ##############################################################################
# Single header (cmake --build build --target single_header)
# ##############################################################################

find_package(Python3 COMPONENTS Interpreter)
if(Python3_FOUND)
  add_custom_target(
    single_header
    COMMAND ${Python3_EXECUTABLE} scripts/amalgamate/amalgamate.py -c
            scripts/amalgamate/config.json -s . -p scripts/amalgamate/prologue.h
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    COMMENT "Generating single_include/mote/mote.h"
    VERBATIM)
else()
  message(STATUS "Python 3 not found: `single_header` target unavailable.")
endif()

# ##############################################################################
# Examples
# ##############################################################################

file(GLOB example_sources CONFIGURE_DEPENDS
     "${CMAKE_CURRENT_SOURCE_DIR}/examples/*.cc")

foreach(example_source ${example_sources})
  get_filename_component(example_name ${example_source} NAME_WE)
  add_executable(${example_name} ${example_source})
  target_link_libraries(${example_name} PRIVATE mote::mote)
  set_target_properties(
    ${example_name}
    PROPERTIES CXX_STANDARD 17
               CXX_STANDARD_REQUIRED ON
               RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/examples)
endforeach()

# ##############################################################################
# Tests
# ##############################################################################

include(cmake/doctest.cmake)
