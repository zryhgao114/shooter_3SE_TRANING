// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#include "rm_studio/watch.hpp"

#include <cstring>

extern "C" {
extern const rm_studio::WatchDescriptor __start_rm_studio_watch[] __attribute__((weak));
extern const rm_studio::WatchDescriptor __stop_rm_studio_watch[] __attribute__((weak));
}

namespace rm_studio {

WatchRegistry WatchRegistry::FromLinker() {
    return WatchRegistry(__start_rm_studio_watch, __stop_rm_studio_watch);
}

const WatchDescriptor* WatchRegistry::Find(uint32_t id) const {
    for (std::size_t i = 0; i < Count(); ++i) {
        if (begin_[i].id == id) {
            return &begin_[i];
        }
    }
    return nullptr;
}

bool WatchRegistry::Read(const WatchDescriptor& descriptor, WatchValue* out) {
    if (out == nullptr || descriptor.address == nullptr) {
        return false;
    }

    std::memset(out->raw, 0, sizeof(out->raw));

    std::size_t width = 0;
    switch (descriptor.type) {
        case WatchType::F32:
        case WatchType::I32:
        case WatchType::U32:
            width = 4;
            break;

        case WatchType::I16:
        case WatchType::U16:
            width = 2;
            break;

        case WatchType::I8:
        case WatchType::U8:
        case WatchType::Bool:
            width = 1;
            break;
    }

    // Do not cast away volatile. Watch variables can be updated by another
    // task/ISR while the low-priority Studio task observes them. A byte-wise
    // volatile copy is bounded to four bytes and runs only for active watches.
    const auto* source = static_cast<const volatile uint8_t*>(descriptor.address);
    for (std::size_t i = 0; i < width; ++i) {
        out->raw[i] = source[i];
    }
    return width != 0;
}

bool SubscriptionTable::Subscribe(const WatchDescriptor* descriptor, uint16_t hz,
                                  uint32_t now_us, uint8_t* slot_out) {
    if (descriptor == nullptr || hz == 0 || descriptor->max_hz == 0) {
        return false;
    }

    if (hz > descriptor->max_hz) {
        hz = descriptor->max_hz;
    }

    for (std::size_t i = 0; i < kMaxActiveWatch; ++i) {
        ActiveWatch& slot = slots_[i];
        if (slot.active && slot.desc != nullptr && slot.desc->id == descriptor->id) {
            slot.period_us = 1000000u / hz;
            slot.next_due_us = now_us;
            if (slot_out != nullptr) {
                *slot_out = slot.slot;
            }
            return true;
        }
    }

    for (std::size_t i = 0; i < kMaxActiveWatch; ++i) {
        ActiveWatch& slot = slots_[i];
        if (!slot.active) {
            slot = ActiveWatch{
                descriptor,
                1000000u / hz,
                now_us,
                static_cast<uint8_t>(i),
                true,
            };
            if (slot_out != nullptr) {
                *slot_out = static_cast<uint8_t>(i);
            }
            return true;
        }
    }

    return false;
}

bool SubscriptionTable::Unsubscribe(uint32_t id) {
    for (auto& slot : slots_) {
        if (slot.active && slot.desc != nullptr && slot.desc->id == id) {
            slot = {};
            return true;
        }
    }
    return false;
}

void SubscriptionTable::Clear() {
    for (auto& slot : slots_) {
        slot = {};
    }
}

std::size_t SubscriptionTable::Count() const {
    std::size_t count = 0;
    for (const auto& slot : slots_) {
        if (slot.active) {
            ++count;
        }
    }
    return count;
}

bool SubscriptionTable::Contains(uint32_t id) const {
    for (const auto& slot : slots_) {
        if (slot.active && slot.desc != nullptr && slot.desc->id == id) {
            return true;
        }
    }
    return false;
}

uint32_t SubscriptionTable::RecommendedWaitMs(uint32_t now_us, uint32_t idle_ms) const {
    uint32_t best = idle_ms;
    bool any_active = false;

    for (const auto& slot : slots_) {
        if (!slot.active || slot.desc == nullptr) {
            continue;
        }

        any_active = true;
        const int32_t delta_us = static_cast<int32_t>(slot.next_due_us - now_us);
        if (delta_us <= 0) {
            return 1u;
        }

        const uint32_t wait_ms =
            (static_cast<uint32_t>(delta_us) + 999u) / 1000u;
        if (wait_ms < best) {
            best = wait_ms;
        }
    }

    return any_active ? (best != 0u ? best : 1u) : idle_ms;
}

uint32_t SubscriptionTable::EstimatedBytesPerSecond() const {
    uint64_t sample_bytes = 0;
    uint64_t total_hz = 0;

    for (const auto& slot : slots_) {
        if (!slot.active || slot.period_us == 0) {
            continue;
        }

        const uint32_t hz = 1000000u / slot.period_us;
        total_hz += hz;
        // Wire format per sample: slot + type + fixed 8-byte value.
        sample_bytes += static_cast<uint64_t>(hz) * 10u;
    }

    // Sample frames have 15 bytes of fixed overhead (RM header/trailer plus
    // count/timestamp). The scheduler never emits more than one sample frame
    // per millisecond, so reserve a conservative bounded framing cost.
    const uint64_t frame_hz = total_hz > 1000u ? 1000u : total_hz;
    const uint64_t total = sample_bytes + frame_hz * 15u;

    constexpr uint64_t kMaxU32 = 0xFFFFFFFFull;
    return total > kMaxU32 ? 0xFFFFFFFFu : static_cast<uint32_t>(total);
}

}  // namespace rm_studio
