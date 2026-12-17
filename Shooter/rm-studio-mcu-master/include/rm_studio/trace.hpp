// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "rm_studio/config.hpp"
#include "rm_studio/io.hpp"
#include "rm_studio/watch.hpp"

namespace rm_studio {

enum class TraceKind : uint8_t {
    Event = 1,
    ScopeBegin = 2,
    ScopeEnd = 3,
    TaskIn = 4,
    TaskOut = 5,
    IrqIn = 6,
    IrqOut = 7,
};

struct TraceEvent {
    uint32_t timestamp_us{0};
    uint32_t id{0};
    uint32_t value{0};
    TraceKind kind{TraceKind::Event};
    uint8_t reserved[3]{};
};

struct TraceDescriptor {
    uint32_t id{0};
    const char* name{nullptr};
};

constexpr uint32_t TraceId(const char* name) {
    return StableWatchId("trace", name);
}

class TraceRegistry {
 public:
    TraceRegistry(const TraceDescriptor* begin, const TraceDescriptor* end)
        : begin_(begin), end_(end) {}

    static TraceRegistry FromLinker();

    std::size_t Count() const {
        return begin_ != nullptr && end_ != nullptr && end_ >= begin_
                   ? static_cast<std::size_t>(end_ - begin_)
                   : 0u;
    }

    const TraceDescriptor* At(std::size_t index) const {
        return index < Count() ? begin_ + index : nullptr;
    }

 private:
    const TraceDescriptor* begin_{nullptr};
    const TraceDescriptor* end_{nullptr};
};

class TraceRecorder {
 public:
    void Configure(Clock clock) {
        clock_ = clock;
        clock_configured_ = clock.now_us != nullptr;
    }

    void SetEnabled(bool enabled) {
        enabled_.store(enabled, std::memory_order_release);
        if (!enabled) {
            Clear();
        }
    }

    bool Enabled() const { return enabled_.load(std::memory_order_acquire); }
    bool TryPush(uint32_t id, TraceKind kind, uint32_t value = 0);
    bool Pop(TraceEvent* out);

    void Clear() {
        // Disabling happens before Clear(). If a producer is already inside a
        // probe, do not wait on it; leave the old indices and let the next
        // explicit Clear retry instead of ever blocking a vehicle task.
        if (producer_lock_.test_and_set(std::memory_order_acquire)) {
            return;
        }
        head_.store(0u, std::memory_order_relaxed);
        tail_.store(0u, std::memory_order_relaxed);
        dropped_.store(0u, std::memory_order_relaxed);
        producer_lock_.clear(std::memory_order_release);
    }

    uint32_t Dropped() const {
        return dropped_.load(std::memory_order_relaxed);
    }
    static TraceRecorder& Global();

 private:
    Clock clock_{};
    bool clock_configured_{false};
    TraceEvent events_[kMaxTraceEvents]{};
    std::atomic<uint16_t> head_{0u};
    std::atomic<uint16_t> tail_{0u};
    std::atomic<uint32_t> dropped_{0u};
    std::atomic<bool> enabled_{false};
    std::atomic_flag producer_lock_ = ATOMIC_FLAG_INIT;
};

class TraceScope {
 public:
    explicit TraceScope(uint32_t id)
        : id_(id), armed_(TraceRecorder::Global().Enabled()) {
        if (armed_) {
            TraceRecorder::Global().TryPush(id_, TraceKind::ScopeBegin);
        }
    }

    ~TraceScope() {
        if (armed_) {
            TraceRecorder::Global().TryPush(id_, TraceKind::ScopeEnd);
        }
    }

 private:
    uint32_t id_;
    bool armed_;
};

}  // namespace rm_studio

#if RM_STUDIO_ENABLE && RM_STUDIO_TRACE_ENABLE
#define RM_STUDIO_TRACE_JOIN2(a, b) a##b
#define RM_STUDIO_TRACE_JOIN(a, b) RM_STUDIO_TRACE_JOIN2(a, b)
#if defined(__GNUC__)
#define RM_STUDIO_TRACE_SECTION \
    __attribute__((used, section("rm_studio_trace"), aligned(4)))
#else
#define RM_STUDIO_TRACE_SECTION
#endif
#define RM_TRACE_DECLARE(NAME)                                                   \
    namespace {                                                                  \
    const ::rm_studio::TraceDescriptor                                           \
        RM_STUDIO_TRACE_JOIN(_rm_trace_desc_, __COUNTER__)                      \
        RM_STUDIO_TRACE_SECTION = {::rm_studio::TraceId(NAME), NAME};            \
    }
#define RM_TRACE_EVENT(NAME)                                                     \
    do {                                                                         \
        if (::rm_studio::TraceRecorder::Global().Enabled()) {                   \
            ::rm_studio::TraceRecorder::Global().TryPush(                       \
                ::rm_studio::TraceId(NAME), ::rm_studio::TraceKind::Event);     \
        }                                                                        \
    } while (0)
#define RM_TRACE_EVENT_VALUE(NAME, VALUE)                                        \
    do {                                                                         \
        if (::rm_studio::TraceRecorder::Global().Enabled()) {                   \
            ::rm_studio::TraceRecorder::Global().TryPush(                       \
                ::rm_studio::TraceId(NAME), ::rm_studio::TraceKind::Event,      \
                static_cast<uint32_t>(VALUE));                                   \
        }                                                                        \
    } while (0)
#define RM_TRACE_SCOPE(NAME)                                                     \
    ::rm_studio::TraceScope RM_STUDIO_TRACE_JOIN(_rm_scope_, __COUNTER__)(      \
        ::rm_studio::TraceId(NAME))
#else
#define RM_TRACE_DECLARE(...) ((void)0)
#define RM_TRACE_EVENT(...) ((void)0)
#define RM_TRACE_EVENT_VALUE(...) ((void)0)
#define RM_TRACE_SCOPE(...) ((void)0)
#endif
