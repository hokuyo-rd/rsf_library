# rsf_library - native C++ client for the Hokuyo RSF-X001 localization sensor.
# SPDX-License-Identifier: Apache-2.0
#
# Standalone build:
#   cmake -S rsf_library -B build && cmake --build build
#
# It is also pulled in by the rsf_node2 ament package through add_subdirectory,
# in which case RSF_BUILD_EXAMPLES / RSF_BUILD_TESTS are set by the parent.

cmake_minimum_required(VERSION 3.14)
project(rsf_library VERSION 0.1.0 LANGUAGES CXX)

option(RSF_BUILD_EXAMPLES "Build the rsf_driver sample application" ON)
option(RSF_BUILD_TESTS "Build the unit tests" ON)
option(RSF_INSTALL "Generate install rules" ON)

# Only for a standalone configure; when the ament package pulls this in with
# add_subdirectory the parent has already chosen. Without a build type CMake
# emits no -O flag, and the CRC over every received byte then costs several
# times what it should.
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
  endif()
endif()

# ******************** Core library ********************

add_library(rsf_library
  src/cdr.cpp
  src/client.cpp
  src/decoder.cpp
  src/encoder.cpp
  src/frame_parser.cpp
  src/mcap_writer.cpp
  src/protocol.cpp
  src/recorder.cpp
  src/recorder_config.cpp
  src/ros2_bridge.cpp
  src/tcp_socket.cpp
  src/types.cpp)
add_library(rsf::rsf_library ALIAS rsf_library)

target_include_directories(rsf_library PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

target_compile_features(rsf_library PUBLIC cxx_std_17)
set_target_properties(rsf_library PROPERTIES
  POSITION_INDEPENDENT_CODE ON
  VERSION ${PROJECT_VERSION}
  SOVERSION ${PROJECT_VERSION_MAJOR})

if(MSVC)
  # CMake seeds CMAKE_CXX_FLAGS with /W3, and appending /W4 on top of it makes
  # cl emit D9025 on every translation unit. Drop the default level instead.
  # This is a directory scoped variable, so it does not leak to the parent
  # project when this directory is pulled in with add_subdirectory.
  string(REGEX REPLACE "/W[0-4]" "" CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS}")
  target_compile_options(rsf_library PRIVATE /W4)
  target_compile_definitions(rsf_library PRIVATE _CRT_SECURE_NO_WARNINGS)
else()
  target_compile_options(rsf_library PRIVATE -Wall -Wextra -Wpedantic)
endif()

find_package(Threads REQUIRED)
target_link_libraries(rsf_library PUBLIC Threads::Threads)
if(WIN32)
  target_link_libraries(rsf_library PUBLIC ws2_32)
endif()

# ******************** Sample application ********************

if(RSF_BUILD_EXAMPLES)
  # rsf_driver streams from a sensor; rsf_mock_sensor stands in for one, so the
  # pair can be run against each other with no hardware present. rsf_soak is the
  # same stream watched for hours instead of looked at, for stability runs.
  foreach(example rsf_driver rsf_mock_sensor rsf_soak rsf_recorder)
    add_executable(${example} examples/${example}.cpp)
    target_link_libraries(${example} PRIVATE rsf_library)
    target_compile_features(${example} PRIVATE cxx_std_17)
    if(MSVC)
      target_compile_options(${example} PRIVATE /W4)
    else()
      target_compile_options(${example} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
  endforeach()

  # rsf_soak reads its own working set, handle count and CPU time.
  if(WIN32)
    target_link_libraries(rsf_soak PRIVATE psapi)
  endif()
  if(MSVC)
    # The CSV file is written with std::fopen, which MSVC deprecates.
    target_compile_definitions(rsf_soak PRIVATE _CRT_SECURE_NO_WARNINGS)
    target_compile_definitions(rsf_recorder PRIVATE _CRT_SECURE_NO_WARNINGS)
  endif()
endif()

# ******************** Tests ********************

if(RSF_BUILD_TESTS)
  enable_testing()
  add_executable(rsf_library_tests tests/test_rsf_library.cpp)
  target_link_libraries(rsf_library_tests PRIVATE rsf_library)
  target_compile_features(rsf_library_tests PRIVATE cxx_std_17)
  add_test(NAME rsf_library_tests COMMAND rsf_library_tests)
endif()

# ******************** Install ********************

if(RSF_INSTALL)
  include(GNUInstallDirs)

  install(TARGETS rsf_library
    EXPORT rsf_libraryTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})

  install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

  if(RSF_BUILD_EXAMPLES)
    install(TARGETS rsf_driver rsf_mock_sensor rsf_soak rsf_recorder
      RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
  endif()

  install(EXPORT rsf_libraryTargets
    FILE rsf_libraryTargets.cmake
    NAMESPACE rsf::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/rsf_library)
endif()
