// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#include "tune/frame.hpp"

#include <cstring>

#include "tune/crc.hpp"

namespace tune {
namespace {

constexpr uint8_t kMagic0 = 'T';
constexpr uint8_t kMagic1 = 'U';
constexpr std::size_t kHeaderSize = 8;
constexpr std::size_t kTrailerSize = 2;

uint16_t ReadU16(const uint8_t* data) {
    return static_cast<uint16_t>(data[0]) |
           (static_cast<uint16_t>(data[1]) << 8);
}

void WriteU16(uint8_t* data, uint16_t value) {
    data[0] = static_cast<uint8_t>(value & 0xFFu);
    data[1] = static_cast<uint8_t>(value >> 8);
}

}  // namespace

std::size_t EncodeFrame(uint8_t command, uint16_t sequence,
                        const uint8_t* payload, uint16_t payload_len,
                        uint8_t* out, std::size_t capacity) {
    const std::size_t total = kHeaderSize + payload_len + kTrailerSize;
    if (out == nullptr || total > capacity || total > kMaxFrame) {
        return 0;
    }

    out[0] = kMagic0;
    out[1] = kMagic1;
    out[2] = kProtocolVersion;
    out[3] = command;
    WriteU16(out + 4, sequence);
    WriteU16(out + 6, payload_len);

    if (payload_len > 0 && payload != nullptr) {
        std::memcpy(out + kHeaderSize, payload, payload_len);
    }

    WriteU16(out + kHeaderSize + payload_len,
             Crc16(out, kHeaderSize + payload_len));
    return total;
}

void FrameParser::Consume(const uint8_t* data, std::size_t len,
                          FrameCallback callback, void* context) {
    if (data == nullptr || callback == nullptr) {
        return;
    }

    for (std::size_t i = 0; i < len; ++i) {
        if (used_ >= buffer_.size()) {
            used_ = 0;
        }
        buffer_[used_++] = data[i];
        TryParse(callback, context);
    }
}

void FrameParser::TryParse(FrameCallback callback, void* context) {
    while (used_ >= 2) {
        if (buffer_[0] != kMagic0 || buffer_[1] != kMagic1) {
            std::memmove(buffer_.data(), buffer_.data() + 1, --used_);
            continue;
        }

        if (used_ < kHeaderSize) {
            return;
        }

        if (buffer_[2] != kProtocolVersion) {
            std::memmove(buffer_.data(), buffer_.data() + 1, --used_);
            continue;
        }

        const uint16_t payload_len = ReadU16(buffer_.data() + 6);
        const std::size_t total = kHeaderSize + payload_len + kTrailerSize;
        if (total > buffer_.size()) {
            std::memmove(buffer_.data(), buffer_.data() + 1, --used_);
            continue;
        }

        if (used_ < total) {
            return;
        }

        const uint16_t expected = ReadU16(buffer_.data() + kHeaderSize + payload_len);
        const uint16_t actual = Crc16(buffer_.data(), kHeaderSize + payload_len);
        if (expected != actual) {
            std::memmove(buffer_.data(), buffer_.data() + 1, --used_);
            continue;
        }

        const FrameView frame{
            buffer_[3],
            ReadU16(buffer_.data() + 4),
            payload_len > 0 ? buffer_.data() + kHeaderSize : nullptr,
            payload_len,
        };
        callback(frame, context);

        const std::size_t remaining = used_ - total;
        if (remaining > 0) {
            std::memmove(buffer_.data(), buffer_.data() + total, remaining);
        }
        used_ = remaining;
    }
}

}  // namespace tune
