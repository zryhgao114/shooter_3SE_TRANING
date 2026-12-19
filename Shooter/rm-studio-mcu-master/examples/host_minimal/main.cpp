// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#include <cstdio>
#include "rm_studio/bind.hpp"
#include "rm_studio/version.hpp"
#include "tune/bind.hpp"
#include "tune/registry.hpp"

float kp = 8.0f;
float motor_speed = 0.0f;

TUNE_BIND_F32("chassis", "kp", kp, 0.0f, 50.0f, 0.1f,
              tune::WritePolicy::Live)
RM_WATCH_F32("motor", "speed", motor_speed, "rad/s", 100, 500)

int main() {
    const auto params = tune::Registry::FromLinker();
    const auto watches = rm_studio::WatchRegistry::FromLinker();
    std::printf("RM Studio MCU %s: params=%zu watches=%zu\n",
                RM_STUDIO_MCU_VERSION_STRING, params.Count(), watches.Count());
    return (params.Count() == 1u && watches.Count() == 1u) ? 0 : 1;
}
