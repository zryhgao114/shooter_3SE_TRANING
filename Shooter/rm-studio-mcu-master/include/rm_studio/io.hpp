// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#pragma once
#include <cstddef>
#include <cstdint>

namespace rm_studio {

struct Transport {
    void* ctx{nullptr};
    int32_t (*try_read)(void* ctx, uint8_t* dst, std::size_t cap){nullptr};
    int32_t (*try_write)(void* ctx, const uint8_t* src, std::size_t len){nullptr};
};

struct Clock {
    void* ctx{nullptr};
    uint32_t (*now_ms)(void* ctx){nullptr};
    uint32_t (*now_us)(void* ctx){nullptr};
    uint32_t (*cycle_counter)(void* ctx){nullptr};
    uint32_t cycle_hz{0};
};

struct SafetyProvider {
    void* ctx{nullptr};
    uint8_t (*vehicle_state)(void* ctx){nullptr};
};

inline uint32_t NowMs(const Clock& c) { return c.now_ms ? c.now_ms(c.ctx) : 0u; }
inline uint32_t NowUs(const Clock& c) { return c.now_us ? c.now_us(c.ctx) : 0u; }
inline uint32_t Cycles(const Clock& c) { return c.cycle_counter ? c.cycle_counter(c.ctx) : 0u; }

}  // namespace rm_studio
