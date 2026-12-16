// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#include <cassert>
#include <cstring>

#include "tune/frame.hpp"
#include "tune/service.hpp"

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

struct RuntimeContext {
    uint32_t now = 0;
    tune::VehicleState state = tune::VehicleState::Kill;
};

static uint32_t Now(void* context) {
    return static_cast<RuntimeContext*>(context)->now;
}

static tune::VehicleState VehicleState(void* context) {
    return static_cast<RuntimeContext*>(context)->state;
}

static uint8_t RequestStatus(tune::Service& service, uint8_t command,
                             uint16_t sequence, const uint8_t* payload = nullptr,
                             uint16_t payload_len = 0) {
    uint8_t frame[512]{};
    const std::size_t size = tune::EncodeFrame(
        command, sequence, payload, payload_len, frame, sizeof(frame));
    assert(size > 0);

    service.OnRxBytes(frame, size);
    assert(service.TxReady());
    const uint8_t result = service.TxData()[8];
    service.TxConsumed();
    return result;
}

static void PutU32(uint8_t* data, uint32_t value) {
    for (int i = 0; i < 4; ++i) {
        data[i] = static_cast<uint8_t>(value >> (8 * i));
    }
}

int main() {
    MemoryStorage memory;
    tune::StorageBackend backend{&memory, 4096, &Read, &Erase, &Write};
    const auto registry = tune::Registry::FromLinker();
    tune::ConfigStore store(registry, backend);
    assert(store.Init() != tune::BootResult::StorageError);

    RuntimeContext context;
    tune::Service service("HOSTTEST", store,
                          {&Now, &VehicleState, &context}, 1200);

    // No HELLO -> no configuration access.
    assert(RequestStatus(service, static_cast<uint8_t>(tune::Command::GetInfo),
                         1) ==
           static_cast<uint8_t>(tune::Status::SessionRequired));
    assert(RequestStatus(service, static_cast<uint8_t>(tune::Command::Hello),
                         2) == 0);
    assert(service.SessionActive());

    // LIVE write works in KILL and is only Session Current until Save.
    const uint32_t pitch = tune::StableId("pitch_angle", "kp");
    uint8_t payload[16]{};
    PutU32(payload, pitch);
    payload[4] = static_cast<uint8_t>(tune::ParamType::F32);
    const float fifty = 50.0f;
    std::memcpy(payload + 8, &fifty, sizeof(fifty));
    assert(RequestStatus(service,
                         static_cast<uint8_t>(tune::Command::WriteParam), 3,
                         payload, sizeof(payload)) == 0);

    tune::Value current{};
    tune::Value saved{};
    registry.Read(pitch, &current);
    store.ReadCommitted(pitch, &saved);
    assert(current.data.f32 == 50.0f && saved.data.f32 == 40.0f);

    // Heartbeat lease expires -> unsaved Session Current is discarded.
    context.now = 1301;
    service.Poll();
    assert(!service.SessionActive());
    registry.Read(pitch, &current);
    assert(current.data.f32 == 40.0f);

    // MCU enforces vehicle-state policy; not just the UI.
    context.now = 1400;
    assert(RequestStatus(service, static_cast<uint8_t>(tune::Command::Hello),
                         4) == 0);
    context.state = tune::VehicleState::Running;

    const uint32_t limit = tune::StableId("geometry", "pitch_max_rad");
    PutU32(payload, limit);
    payload[4] = static_cast<uint8_t>(tune::ParamType::F32);
    const float limit_value = 0.70f;
    std::memcpy(payload + 8, &limit_value, sizeof(limit_value));
    assert(RequestStatus(service,
                         static_cast<uint8_t>(tune::Command::WriteParam), 5,
                         payload, sizeof(payload)) ==
           static_cast<uint8_t>(tune::Status::StateDenied));
}
