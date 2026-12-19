// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#pragma once
#include <cstddef>
#include <cstdint>

#ifndef TUNE_MAX_PARAMS
#define TUNE_MAX_PARAMS 128
#endif
#ifndef TUNE_MAX_FRAME
#define TUNE_MAX_FRAME 512
#endif
#ifndef TUNE_MAX_SNAPSHOT
#define TUNE_MAX_SNAPSHOT 2304
#endif

namespace tune {
inline constexpr uint32_t kStoreMagic = 0x454E5554u; // TUNE
inline constexpr uint16_t kStoreFormatVersion = 2u;
inline constexpr uint16_t kSchemaVersion = 2u;
inline constexpr uint8_t kProtocolVersion = 2u;
inline constexpr std::size_t kMaxParams = TUNE_MAX_PARAMS;
inline constexpr std::size_t kMaxFrame = TUNE_MAX_FRAME;
inline constexpr std::size_t kMaxSnapshot = TUNE_MAX_SNAPSHOT;
inline constexpr uint32_t kDefaultHeartbeatTimeoutMs = 1200u;
}
