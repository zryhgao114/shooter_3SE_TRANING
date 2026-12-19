# SPDX-FileCopyrightText: 2026 zzy
# SPDX-License-Identifier: LGPL-3.0-or-later
add_executable(rm_studio_host_minimal main.cpp)
target_link_libraries(rm_studio_host_minimal PRIVATE rm_studio::mcu)
target_compile_features(rm_studio_host_minimal PRIVATE cxx_std_17)
