// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#pragma once

#include <cstddef>
#include <cstdint>

namespace rm_studio {

enum class RuntimeTaskState : uint8_t {
    Running = 0,
    Ready = 1,
    Blocked = 2,
    Suspended = 3,
    Deleted = 4,
    Invalid = 5,
};

struct RuntimeTaskInfo {
    uint32_t id{0};
    uint32_t runtime_counter{0};
    uint16_t stack_free_bytes{0};
    uint8_t priority{0};
    RuntimeTaskState state{RuntimeTaskState::Invalid};
    char name[16]{};
};

struct RuntimeProvider {
    void* ctx{nullptr};

    // Snapshot one page of tasks. This callback is invoked only when the PC
    // explicitly requests the Runtime Viewer. It must not run periodically on
    // its own. The implementation may use the RTOS' existing public APIs.
    bool (*snapshot_page)(void* ctx, uint16_t start, uint8_t capacity,
                          RuntimeTaskInfo* out, uint8_t* returned,
                          uint16_t* total_tasks,
                          uint32_t* total_runtime_counter){nullptr};
};

inline bool RuntimeAvailable(const RuntimeProvider& provider) {
    return provider.snapshot_page != nullptr;
}

}  // namespace rm_studio
