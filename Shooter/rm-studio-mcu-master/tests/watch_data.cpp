// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#include <cstdint>
#include "rm_studio/bind.hpp"

float g_pitch = 1.25f;
float g_target = 2.5f;
int16_t g_current = 123;

RM_WATCH_F32("gimbal", "pitch", g_pitch, "rad", 100, 1000)
RM_WATCH_F32("gimbal", "target", g_target, "rad", 100, 1000)
RM_WATCH_I16("motor", "current", g_current, "raw", 50, 500)
