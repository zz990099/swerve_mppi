# Copyright 2026 zz990099
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20)
project(swerve_support_tests LANGUAGES CXX)
find_package(swerve_mppi_core 1.0 CONFIG REQUIRED)
enable_testing()
foreach(name support_tests closed_loop stagnation)
  add_executable(${name} ../${name}.cpp)
  target_link_libraries(${name} PRIVATE swerve_mppi::core)
  target_include_directories(${name} PRIVATE ../../include)
  target_compile_options(${name} PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME ${name} COMMAND ${name})
endforeach()
set_tests_properties(closed_loop stagnation PROPERTIES TIMEOUT 240)

