# SPDX-FileCopyrightText: 2026 zzy
# SPDX-License-Identifier: LGPL-3.0-or-later

cmake_minimum_required(VERSION 3.16)
project(rm_studio_mcu VERSION 2.5.6 LANGUAGES CXX)

option(RM_STUDIO_BUILD_TESTS "Build host-side RM Studio MCU tests" OFF)
option(RM_STUDIO_BUILD_EXAMPLES "Build host-side example" OFF)

add_library(rm_studio_mcu STATIC
    src/monitor_frame.cpp
    src/monitor_service.cpp
    src/studio_runtime.cpp
    src/trace.cpp
    src/watch.cpp
    src/tune/config_store.cpp
    src/tune/crc.cpp
    src/tune/frame.cpp
    src/tune/registry.cpp
    src/tune/service.cpp
)
add_library(rm_studio::mcu ALIAS rm_studio_mcu)

target_compile_features(rm_studio_mcu PUBLIC cxx_std_17)
target_include_directories(rm_studio_mcu
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

# RM Studio MCU intentionally owns no HAL, BSP, UART, USB, RTOS or Flash driver.
# The application provides those operations through callback structs.

include(GNUInstallDirs)
install(TARGETS rm_studio_mcu
    EXPORT rm_studio_mcuTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
)
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT rm_studio_mcuTargets
    NAMESPACE rm_studio::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/rm_studio_mcu
)

if(RM_STUDIO_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

if(RM_STUDIO_BUILD_EXAMPLES)
    add_subdirectory(examples/host_minimal)
endif()
