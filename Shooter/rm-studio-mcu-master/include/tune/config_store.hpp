// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "tune/registry.hpp"
#include "tune/storage.hpp"
#include "tune/tune_config.hpp"

namespace tune {

enum class BootResult : uint8_t {
    Loaded = 0,
    InitializedFactory = 1,
    SchemaReset = 2,
    FactoryDefaultsUpdated = 3,
    StorageError = 4,
};

using ConfigValidator = bool (*)(void* context);

#pragma pack(push, 1)
struct StoreHeader {
    uint32_t magic;
    uint16_t format_version;
    uint16_t schema_version;
    uint32_t generation;
    uint16_t param_count;
    uint16_t payload_size;
    uint16_t crc16;
    uint16_t reserved;
};

struct StoreRecord {
    uint32_t id;
    uint8_t type;
    uint8_t size;
    uint16_t factory_fingerprint;
    uint8_t value[8];
};
#pragma pack(pop)

static_assert(sizeof(StoreHeader) == 20, "StoreHeader ABI");
static_assert(sizeof(StoreRecord) == 16, "StoreRecord ABI");

class ConfigStore {
 public:
    ConfigStore(Registry registry, StorageBackend storage,
                ConfigValidator validator = nullptr,
                void* validator_ctx = nullptr)
        : registry_(registry),
          storage_(storage),
          validator_(validator),
          validator_ctx_(validator_ctx) {}

    BootResult Init();
    bool SaveSession();
    bool ResetFactoryAndSave();
    void DiscardSession();
    bool WriteSession(uint32_t id, const Value& value,
                      bool invoke_apply = true);
    bool ReadCommitted(uint32_t id, Value* out) const;
    void GuardBoundValues();

    bool Dirty() const { return dirty_; }
    uint32_t Generation() const { return generation_; }
    int ActiveSlot() const { return active_slot_; }
    uint32_t GuardViolations() const { return guard_violations_; }
    Registry& Params() { return registry_; }
    const Registry& Params() const { return registry_; }

 private:
    bool LoadSlot(uint8_t slot, std::array<uint8_t, kMaxSnapshot>& buffer,
                  StoreHeader* header) const;
    bool ApplySnapshot(const std::array<uint8_t, kMaxSnapshot>& buffer,
                       const StoreHeader& header, bool* defaults_changed);
    bool BuildSnapshot(uint32_t generation,
                       std::array<uint8_t, kMaxSnapshot>& out,
                       std::size_t* len) const;
    void CaptureCommitted();
    void CaptureExpected();
    void RestoreCommitted();

    static bool Newer(uint32_t a, uint32_t b) {
        return static_cast<int32_t>(a - b) > 0;
    }

    Registry registry_;
    StorageBackend storage_{};
    ConfigValidator validator_{nullptr};
    void* validator_ctx_{nullptr};
    std::array<Value, kMaxParams> committed_{};
    std::array<Value, kMaxParams> expected_{};
    uint32_t generation_{0};
    int active_slot_{-1};
    bool dirty_{false};
    uint32_t guard_violations_{0};
    alignas(4) mutable std::array<uint8_t, kMaxSnapshot> scratch_{};
    alignas(4) mutable std::array<uint8_t, kMaxSnapshot> verify_{};
};

}  // namespace tune
