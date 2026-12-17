// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#include <cassert>
#include <cstdint>
#include "tune/crc.hpp"

int main() {
    const uint8_t frame_prefix[] = {'T','U',2,1,1,0,0,0};
    assert(tune::Crc16(frame_prefix, sizeof(frame_prefix)) == 0xC91Eu);
    assert(tune::Crc16(nullptr, 3) == 0xFFFFu);
}
