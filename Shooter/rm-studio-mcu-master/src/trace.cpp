// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#include "rm_studio/trace.hpp"

extern "C" {
extern const rm_studio::TraceDescriptor __start_rm_studio_trace[]
    __attribute__((weak));
extern const rm_studio::TraceDescriptor __stop_rm_studio_trace[]
    __attribute__((weak));
}

namespace rm_studio {

TraceRegistry TraceRegistry::FromLinker() {
    return TraceRegistry(__start_rm_studio_trace, __stop_rm_studio_trace);
}

TraceRecorder& TraceRecorder::Global() {
    static TraceRecorder recorder;
    return recorder;
}

bool TraceRecorder::TryPush(uint32_t id, TraceKind kind, uint32_t value) {
    if (!Enabled()) {
        return false;
    }

    // Trace probes may run in different application tasks. Never spin or wait
    // in a vehicle task: if another producer is in the few-instruction commit
    // section, drop this diagnostic event instead.
    if (producer_lock_.test_and_set(std::memory_order_acquire)) {
        dropped_.fetch_add(1u, std::memory_order_relaxed);
        return false;
    }

    const uint16_t head = head_.load(std::memory_order_relaxed);
    uint16_t next = static_cast<uint16_t>(head + 1u);
    if (next >= kMaxTraceEvents) {
        next = 0u;
    }

    if (next == tail_.load(std::memory_order_acquire)) {
        dropped_.fetch_add(1u, std::memory_order_relaxed);
        producer_lock_.clear(std::memory_order_release);
        return false;
    }

    TraceEvent& event = events_[head];
    event.timestamp_us = clock_configured_ ? NowUs(clock_) : 0u;
    event.id = id;
    event.value = value;
    event.kind = kind;

    head_.store(next, std::memory_order_release);
    producer_lock_.clear(std::memory_order_release);
    return true;
}

bool TraceRecorder::Pop(TraceEvent* out) {
    if (out == nullptr) {
        return false;
    }

    const uint16_t tail = tail_.load(std::memory_order_relaxed);
    if (tail == head_.load(std::memory_order_acquire)) {
        return false;
    }

    *out = events_[tail];
    uint16_t next = static_cast<uint16_t>(tail + 1u);
    if (next >= kMaxTraceEvents) {
        next = 0u;
    }
    tail_.store(next, std::memory_order_release);
    return true;
}

}  // namespace rm_studio
