# Copyright 2026 zz990099
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20)
project(swerve_mppi_core VERSION 1.0.0 LANGUAGES CXX)
find_package(swerve_chassis_core 1 CONFIG REQUIRED)
find_package(Threads REQUIRED)
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
option(BUILD_TESTING "Build tests" ON)
add_library(swerve_mppi_core src/config.cpp src/model.cpp src/critic.cpp src/controller.cpp)
add_library(swerve_mppi::core ALIAS swerve_mppi_core)
target_link_libraries(swerve_mppi_core PUBLIC swerve_chassis_core::swerve_chassis_core PRIVATE Threads::Threads)
set_target_properties(swerve_mppi_core PROPERTIES EXPORT_NAME core POSITION_INDEPENDENT_CODE ON)
target_compile_features(swerve_mppi_core PUBLIC cxx_std_17)
target_include_directories(swerve_mppi_core PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_compile_options(swerve_mppi_core PRIVATE -Wall -Wextra -Wpedantic)
if(BUILD_TESTING)
  include(CTest)
  add_executable(core_tests tests/core_tests.cpp)
  target_link_libraries(core_tests PRIVATE swerve_mppi::core)
  add_test(NAME core COMMAND core_tests)
  add_executable(heading_tests tests/heading_tests.cpp)
  target_link_libraries(heading_tests PRIVATE swerve_mppi::core)
  add_test(NAME geometric_heading COMMAND heading_tests)
  add_test(NAME installed_consumer COMMAND ${CMAKE_COMMAND}
    "-DDEPENDENCY_PREFIX=${CMAKE_PREFIX_PATH}" -DBUILD_DIR=${CMAKE_CURRENT_BINARY_DIR} -DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
    -DMPPI_CORE_VERSION=${PROJECT_VERSION}
    -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/install_test.cmake)
endif()
install(TARGETS swerve_mppi_core EXPORT swerve_mppi_coreTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(DIRECTORY include/ DESTINATION include)
install(FILES package.xml DESTINATION share/swerve_mppi_core)
configure_package_config_file(
  cmake/swerve_mppi_coreConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/swerve_mppi_coreConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/swerve_mppi_core)
write_basic_package_version_file(
  ${CMAKE_CURRENT_BINARY_DIR}/swerve_mppi_coreConfigVersion.cmake
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY SameMinorVersion)
install(EXPORT swerve_mppi_coreTargets NAMESPACE swerve_mppi:: DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/swerve_mppi_core)
install(FILES
  ${CMAKE_CURRENT_BINARY_DIR}/swerve_mppi_coreConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/swerve_mppi_coreConfigVersion.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/swerve_mppi_core)
