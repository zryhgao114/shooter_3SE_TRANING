// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#include "tune/bind.hpp"

float g_pitch_kp = 40.0f;
float g_yaw_kp = 45.0f;
bool g_inverted = false;
float g_pitch_max_rad = 0.785398163f;

TUNE_BIND_F32_SAFE("pitch_angle", "kp", g_pitch_kp, "", 0.0f, 5000.0f,
                   0.1f, 200.0f, tune::WritePolicy::Live)
TUNE_BIND_F32_SAFE("yaw_angle", "kp", g_yaw_kp, "", 0.0f, 5000.0f,
                   0.1f, 200.0f, tune::WritePolicy::Live)
TUNE_BIND_BOOL("geometry", "inverted", g_inverted, tune::WritePolicy::KillOnly)

TUNE_BIND_F32_SAFE("geometry", "pitch_max_rad", g_pitch_max_rad, "rad", 0.05f, 0.872664626f, 0.001f, 0.10f, tune::WritePolicy::KillOnly)
