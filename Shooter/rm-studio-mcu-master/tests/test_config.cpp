// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#include <cassert>
#include <cstring>

#include "tune/config_store.hpp"
#include "tune/crc.hpp"

struct MemoryStorage {
    unsigned char slots[2][4096];

    MemoryStorage() { std::memset(slots, 0xFF, sizeof(slots)); }
};

static bool Read(void* context, uint8_t slot, size_t offset, void* data,
                 size_t length) {
    auto* memory = static_cast<MemoryStorage*>(context);
    if (slot > 1 || offset + length > 4096) {
        return false;
    }
    std::memcpy(data, memory->slots[slot] + offset, length);
    return true;
}

static bool Erase(void* context, uint8_t slot) {
    auto* memory = static_cast<MemoryStorage*>(context);
    if (slot > 1) {
        return false;
    }
    std::memset(memory->slots[slot], 0xFF, 4096);
    return true;
}

static bool Write(void* context, uint8_t slot, size_t offset, const void* data,
                  size_t length) {
    auto* memory = static_cast<MemoryStorage*>(context);
    if (slot > 1 || offset + length > 4096) {
        return false;
    }
    std::memcpy(memory->slots[slot] + offset, data, length);
    return true;
}

static void CorruptFactoryFingerprintFor(MemoryStorage& memory, int slot,
                                         uint32_t id) {
    auto* header = reinterpret_cast<tune::StoreHeader*>(memory.slots[slot]);
    auto* records = reinterpret_cast<tune::StoreRecord*>(
        memory.slots[slot] + sizeof(tune::StoreHeader));

    bool found = false;
    for (uint16_t i = 0; i < header->param_count; ++i) {
        if (records[i].id == id) {
            records[i].factory_fingerprint ^= 0x55AAu;
            found = true;
            break;
        }
    }
    assert(found);

    header->crc16 = 0;
    header->crc16 = tune::Crc16(memory.slots[slot], header->payload_size);
}

int main() {
    MemoryStorage memory;
    tune::StorageBackend backend{&memory, 4096, &Read, &Erase, &Write};
    const auto registry = tune::Registry::FromLinker();
    const auto pitch = tune::StableId("pitch_angle", "kp");
    const auto yaw = tune::StableId("yaw_angle", "kp");

    tune::ConfigStore config(registry, backend);
    assert(config.Init() != tune::BootResult::StorageError);

    // Session write is temporary and Discard restores EEPROM Saved.
    assert(config.WriteSession(pitch, tune::Value::F32(50)));
    assert(config.Dirty());
    config.DiscardSession();
    tune::Value value{};
    registry.Read(pitch, &value);
    assert(value.data.f32 == 40.0f);

    // Save two per-device values.
    assert(config.WriteSession(pitch, tune::Value::F32(50)));
    assert(config.WriteSession(yaw, tune::Value::F32(55)));
    assert(config.SaveSession());
    const int saved_slot = config.ActiveSlot();

    tune::ConfigStore loaded(registry, backend);
    assert(loaded.Init() == tune::BootResult::Loaded);
    registry.Read(pitch, &value);
    assert(value.data.f32 == 50.0f);
    registry.Read(yaw, &value);
    assert(value.data.f32 == 55.0f);

    // Config ownership guard restores an accidental application write.
    float* raw = static_cast<float*>(registry.Find(pitch)->value_ptr);
    *raw = 9999.0f;
    loaded.GuardBoundValues();
    registry.Read(pitch, &value);
    assert(value.data.f32 == 50.0f);
    assert(loaded.GuardViolations() == 1);

    // Simulate a new firmware where only pitch.kp's code default changed.
    CorruptFactoryFingerprintFor(memory, saved_slot, pitch);
    tune::ConfigStore migrated(registry, backend);
    assert(migrated.Init() == tune::BootResult::FactoryDefaultsUpdated);
    registry.Read(pitch, &value);
    assert(value.data.f32 == 40.0f);
    registry.Read(yaw, &value);
    assert(value.data.f32 == 55.0f);
}
