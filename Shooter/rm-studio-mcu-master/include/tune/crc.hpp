// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#pragma once
#include <cstddef>
#include <cstdint>

namespace tune {
// Standalone protocol/storage CRC16 used by RM Studio MCU.
uint16_t Crc16(const uint8_t* data, std::size_t len);
}
