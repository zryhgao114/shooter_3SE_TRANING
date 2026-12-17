// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

// This file is intentionally a porting skeleton and is not compiled by the
// standalone library. Replace App* placeholders with existing BSP/application
// APIs. Do not create another UART/USB/Flash abstraction layer.

#include "rm_studio/monitor_service.hpp"
#include "rm_studio/studio_runtime.hpp"
#include "rm_studio/trace.hpp"
#include "tune/config_store.hpp"
#include "tune/registry.hpp"
#include "tune/service.hpp"

namespace {

int32_t TryRead(void*, uint8_t* dst, std::size_t cap) {
    // return AppDebugReadNonBlocking(dst, cap);
    (void)dst; (void)cap; return 0;
}

int32_t TryWrite(void*, const uint8_t* src, std::size_t len) {
    // return AppDebugWriteNonBlocking(src, len);
    (void)src; return static_cast<int32_t>(len);
}

uint32_t NowMs(void*) { /* return AppNowMs(); */ return 0; }
uint32_t NowUs(void*) { /* return AppNowUs(); */ return 0; }

tune::VehicleState VehicleState(void*) {
    // Map your existing safety state here.
    return tune::VehicleState::Kill;
}

bool FlashRead(void*, uint8_t slot, std::size_t off, void* dst, std::size_t len) {
    // return AppFlashRead(slot, off, dst, len);
    (void)slot; (void)off; (void)dst; (void)len; return false;
}
bool FlashErase(void*, uint8_t slot) {
    // return AppFlashEraseSlot(slot);
    (void)slot; return false;
}
bool FlashWrite(void*, uint8_t slot, std::size_t off, const void* src, std::size_t len) {
    // return AppFlashWrite(slot, off, src, len);
    (void)slot; (void)off; (void)src; (void)len; return false;
}

}  // namespace

// Construct these once during application startup, preferably using static
// storage if your firmware avoids heap allocation.
void RMStudioIntegrationSketch() {
    auto params = tune::Registry::FromLinker();
    tune::StorageBackend storage{nullptr, 4096, FlashRead, FlashErase, FlashWrite};

    static tune::ConfigStore config(params, storage);
    (void)config.Init();

    static tune::Service tune_service(
        "BOARD", config, {NowMs, VehicleState, nullptr});

    const rm_studio::Clock clock{nullptr, NowMs, NowUs, nullptr, 0};
    rm_studio::TraceRecorder::Global().Configure(clock);

    static rm_studio::MonitorService monitor(
        "BOARD", rm_studio::WatchRegistry::FromLinker(), clock);

    const rm_studio::Transport transport{nullptr, TryRead, TryWrite};
    static rm_studio::StudioRuntime runtime(transport, monitor, &tune_service);

    // In a low-priority task/event loop:
    // runtime.ProcessOneSlice();
}
