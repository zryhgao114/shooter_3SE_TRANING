// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "rm_studio/config.hpp"

namespace rm_studio {

struct MonitorFrameView {
    uint8_t command{0};
    uint16_t sequence{0};
    const uint8_t* payload{nullptr};
    uint16_t payload_len{0};
};

using MonitorFrameCallback = void (*)(const MonitorFrameView&, void*);

std::size_t EncodeMonitorFrame(uint8_t command, uint16_t sequence,
                               const uint8_t* payload, uint16_t payload_len,
                               uint8_t* out, std::size_t capacity);

class MonitorFrameParser {
 public:
    void Consume(const uint8_t* data, std::size_t len,
                 MonitorFrameCallback callback, void* context);
    void Reset() { used_ = 0; }

 private:
    void TryParse(MonitorFrameCallback callback, void* context);

    std::array<uint8_t, RM_STUDIO_RX_BUFFER> buffer_{};
    std::size_t used_{0};
};

}  // namespace rm_studio
