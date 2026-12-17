# SPDX-FileCopyrightText: 2026 zzy
# SPDX-License-Identifier: LGPL-3.0-or-later

function(rm_studio_add_test name)
    add_executable(${name} ${ARGN})
    target_link_libraries(${name} PRIVATE rm_studio::mcu)
    target_compile_features(${name} PRIVATE cxx_std_17)
    add_test(NAME ${name} COMMAND ${name})
endfunction()

rm_studio_add_test(rm_studio_crc test_crc.cpp)
rm_studio_add_test(rm_studio_empty_registry test_empty_registry.cpp)
rm_studio_add_test(rm_studio_registry test_registry.cpp param_data.cpp)
rm_studio_add_test(rm_studio_config test_config.cpp param_data.cpp)
rm_studio_add_test(rm_studio_protocol test_protocol.cpp param_data.cpp)
rm_studio_add_test(rm_studio_monitor test_monitor.cpp watch_data.cpp)
