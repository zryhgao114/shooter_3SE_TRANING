// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#pragma once
#include <cstddef>
#include <cstdint>

#ifndef RM_STUDIO_ENABLE
#define RM_STUDIO_ENABLE 1
#endif
#ifndef RM_STUDIO_TUNE_ENABLE
#define RM_STUDIO_TUNE_ENABLE 1
#endif
#ifndef RM_STUDIO_WATCH_ENABLE
#define RM_STUDIO_WATCH_ENABLE 1
#endif
#ifndef RM_STUDIO_TRACE_ENABLE
#define RM_STUDIO_TRACE_ENABLE 1
#endif
#ifndef RM_STUDIO_MAX_WATCH
#define RM_STUDIO_MAX_WATCH 48
#endif
#ifndef RM_STUDIO_MAX_TRACE_EVENTS
#define RM_STUDIO_MAX_TRACE_EVENTS 48
#endif
#ifndef RM_STUDIO_RX_BUFFER
#define RM_STUDIO_RX_BUFFER 256
#endif
#ifndef RM_STUDIO_TX_BUFFER
#define RM_STUDIO_TX_BUFFER 256
#endif
#ifndef RM_STUDIO_HEARTBEAT_TIMEOUT_MS
#define RM_STUDIO_HEARTBEAT_TIMEOUT_MS 1200u
#endif
#ifndef RM_STUDIO_DEFAULT_BUDGET_BPS
#define RM_STUDIO_DEFAULT_BUDGET_BPS 80000u
#endif

namespace rm_studio {
inline constexpr std::size_t kMaxActiveWatch = RM_STUDIO_MAX_WATCH;
inline constexpr std::size_t kMaxTraceEvents = RM_STUDIO_MAX_TRACE_EVENTS;
inline constexpr uint32_t kHeartbeatTimeoutMs = RM_STUDIO_HEARTBEAT_TIMEOUT_MS;
inline constexpr uint32_t kDefaultBudgetBps = RM_STUDIO_DEFAULT_BUDGET_BPS;
}
