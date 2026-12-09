# Copyright 2026 zz990099
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20)
project(consumer LANGUAGES CXX)
find_package(swerve_mppi_core ${MPPI_CORE_VERSION} CONFIG REQUIRED)
add_executable(consumer main.cpp)
target_link_libraries(consumer PRIVATE swerve_mppi::core)
enable_testing()
add_test(NAME consumer COMMAND consumer)
