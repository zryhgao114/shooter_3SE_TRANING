// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "tune/tune_config.hpp"

namespace tune {

struct FrameView {
    uint8_t command{0};
    uint16_t sequence{0};
    const uint8_t* payload{nullptr};
    uint16_t payload_len{0};
};

using FrameCallback = void (*)(const FrameView&, void*);

std::size_t EncodeFrame(uint8_t command, uint16_t sequence,
                        const uint8_t* payload, uint16_t payload_len,
                        uint8_t* out, std::size_t capacity);

class FrameParser {
 public:
    void Consume(const uint8_t* data, std::size_t len, FrameCallback callback,
                 void* context);
    void Reset() { used_ = 0; }

 private:
    void TryParse(FrameCallback callback, void* context);

    std::array<uint8_t, kMaxFrame> buffer_{};
    std::size_t used_{0};
};

}  // namespace tune
