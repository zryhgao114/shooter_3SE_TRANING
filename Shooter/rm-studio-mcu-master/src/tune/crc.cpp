// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#include "tune/crc.hpp"

namespace tune {

uint16_t Crc16(const uint8_t* data, std::size_t len) {
    if (data == nullptr) {
        return 0xFFFFu;
    }

    // Reflected CRC-16 polynomial 0x8408, initial value 0xFFFF.
    // This matches the RM Studio v2 protocol/storage checksum used by V256,
    // while keeping this standalone library independent of board BSP code.
    uint16_t crc = 0xFFFFu;
    while (len-- != 0u) {
        crc ^= static_cast<uint16_t>(*data++);
        for (uint8_t bit = 0; bit < 8u; ++bit) {
            crc = (crc & 1u) != 0u
                      ? static_cast<uint16_t>((crc >> 1u) ^ 0x8408u)
                      : static_cast<uint16_t>(crc >> 1u);
        }
    }
    return crc;
}

}  // namespace tune
