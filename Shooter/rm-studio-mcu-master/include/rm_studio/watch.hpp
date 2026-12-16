// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "rm_studio/config.hpp"

namespace rm_studio {

enum class WatchType : uint8_t {
    F32 = 1,
    I32 = 2,
    U32 = 3,
    Bool = 4,
    I16 = 5,
    U16 = 6,
    I8 = 7,
    U8 = 8,
};

struct WatchValue {
    uint8_t raw[8]{};
};

struct WatchDescriptor {
    uint32_t id{0};
    const char* group{nullptr};
    const char* name{nullptr};
    const char* unit{nullptr};
    const volatile void* address{nullptr};
    WatchType type{WatchType::F32};
    uint16_t recommended_hz{50};
    uint16_t max_hz{1000};
};

constexpr uint32_t HashAppend(uint32_t hash, const char* text) {
    while (text != nullptr && *text != '\0') {
        hash ^= static_cast<uint8_t>(*text++);
        hash *= 16777619u;
    }
    return hash;
}

constexpr uint32_t StableWatchId(const char* group, const char* name) {
    uint32_t hash = 2166136261u;
    hash = HashAppend(hash, group);
    hash ^= static_cast<uint8_t>('.');
    hash *= 16777619u;
    return HashAppend(hash, name);
}

class WatchRegistry {
 public:
    WatchRegistry(const WatchDescriptor* begin, const WatchDescriptor* end)
        : begin_(begin), end_(end) {}

    static WatchRegistry FromLinker();

    std::size_t Count() const {
        return begin_ != nullptr && end_ != nullptr && end_ >= begin_
                   ? static_cast<std::size_t>(end_ - begin_)
                   : 0u;
    }

    const WatchDescriptor* At(std::size_t index) const {
        return index < Count() ? begin_ + index : nullptr;
    }

    const WatchDescriptor* Find(uint32_t id) const;
    static bool Read(const WatchDescriptor& descriptor, WatchValue* out);

 private:
    const WatchDescriptor* begin_{nullptr};
    const WatchDescriptor* end_{nullptr};
};

struct ActiveWatch {
    const WatchDescriptor* desc{nullptr};
    uint32_t period_us{0};
    uint32_t next_due_us{0};
    uint8_t slot{0};
    bool active{false};
};

class SubscriptionTable {
 public:
    bool Subscribe(const WatchDescriptor* descriptor, uint16_t hz,
                   uint32_t now_us, uint8_t* slot_out = nullptr);
    bool Unsubscribe(uint32_t id);
    void Clear();
    std::size_t Count() const;
    bool Contains(uint32_t id) const;
    uint32_t RecommendedWaitMs(uint32_t now_us, uint32_t idle_ms = 100u) const;

    ActiveWatch* At(std::size_t index) {
        return index < kMaxActiveWatch ? &slots_[index] : nullptr;
    }

    const ActiveWatch* At(std::size_t index) const {
        return index < kMaxActiveWatch ? &slots_[index] : nullptr;
    }

    uint32_t EstimatedBytesPerSecond() const;

 private:
    ActiveWatch slots_[kMaxActiveWatch]{};
};

}  // namespace rm_studio
