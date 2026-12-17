// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#include <cassert>
#include <cstdint>

#include "rm_studio/monitor_frame.hpp"
#include "rm_studio/monitor_service.hpp"
#include "rm_studio/runtime.hpp"
#include "rm_studio/trace.hpp"

struct ClockContext {
    uint32_t ms = 0;
    uint32_t us = 0;
};

static uint32_t NowMs(void* context) {
    return static_cast<ClockContext*>(context)->ms;
}

static uint32_t NowUs(void* context) {
    return static_cast<ClockContext*>(context)->us;
}

static uint8_t RequestStatus(rm_studio::MonitorService& service, uint8_t command,
                             uint16_t sequence, const uint8_t* payload = nullptr,
                             uint16_t payload_len = 0) {
    uint8_t frame[256]{};
    const std::size_t size = rm_studio::EncodeMonitorFrame(
        command, sequence, payload, payload_len, frame, sizeof(frame));
    assert(size > 0);

    service.OnRxBytes(frame, size);
    assert(service.TxReady());
    const uint8_t result = service.TxData()[8];
    service.TxConsumed();
    return result;
}


static bool RuntimeSnapshot(void*, uint16_t start, uint8_t capacity,
                            rm_studio::RuntimeTaskInfo* out, uint8_t* returned,
                            uint16_t* total_tasks,
                            uint32_t* total_runtime_counter) {
    *total_tasks = 2;
    *total_runtime_counter = 1000;
    *returned = 0;
    if (start >= 2 || capacity == 0) {
        return true;
    }

    rm_studio::RuntimeTaskInfo info{};
    info.id = static_cast<uint32_t>(start + 1u);
    info.runtime_counter = start == 0 ? 600u : 400u;
    info.stack_free_bytes = 256u;
    info.priority = 3u;
    info.state = rm_studio::RuntimeTaskState::Ready;
    info.name[0] = start == 0 ? 'A' : 'B';
    out[0] = info;
    *returned = 1u;
    return true;
}

static void PutU32(uint8_t* data, uint32_t value) {
    for (int i = 0; i < 4; ++i) {
        data[i] = static_cast<uint8_t>((value >> (8 * i)) & 0xFFu);
    }
}

int main() {
    ClockContext context;
    rm_studio::Clock clock{&context, &NowMs, &NowUs, nullptr, 0};
    const auto registry = rm_studio::WatchRegistry::FromLinker();
    assert(registry.Count() == 3);

    rm_studio::TraceRecorder::Global().Configure(clock);
    rm_studio::RuntimeProvider runtime{nullptr, &RuntimeSnapshot};
    rm_studio::MonitorService service("HOST", registry, clock, 1200, runtime);

    assert(RequestStatus(service,
                         static_cast<uint8_t>(rm_studio::MonitorCommand::GetInfo),
                         1) ==
           static_cast<uint8_t>(rm_studio::MonitorStatus::SessionRequired));
    assert(RequestStatus(service,
                         static_cast<uint8_t>(rm_studio::MonitorCommand::Hello),
                         2) == 0);

    // Runtime snapshots use an injected public-provider callback and do not
    // require the common core to know FreeRTOS.
    uint8_t runtime_request[3]{0, 0, 1};
    uint8_t runtime_frame[256]{};
    const std::size_t runtime_size = rm_studio::EncodeMonitorFrame(
        static_cast<uint8_t>(rm_studio::MonitorCommand::RuntimeTasks), 20,
        runtime_request, sizeof(runtime_request), runtime_frame,
        sizeof(runtime_frame));
    service.OnRxBytes(runtime_frame, runtime_size);
    assert(service.TxReady());
    assert(service.TxData()[8] ==
           static_cast<uint8_t>(rm_studio::MonitorStatus::Ok));
    assert(service.TxData()[9] == 2u);  // total tasks, little endian
    assert(service.TxData()[11] == 1u);  // returned records
    service.TxConsumed();

    // Trace upload is batched: one async frame can carry multiple fixed-size
    // events without adding any work to the producer other than ring writes.
    rm_studio::TraceRecorder::Global().SetEnabled(true);
    context.us = 100u;
    assert(rm_studio::TraceRecorder::Global().TryPush(1u,
        rm_studio::TraceKind::Event, 11u));
    context.us = 110u;
    assert(rm_studio::TraceRecorder::Global().TryPush(2u,
        rm_studio::TraceKind::Event, 22u));
    service.Poll();
    assert(service.TxReady());
    assert(service.TxData()[3] ==
           static_cast<uint8_t>(rm_studio::MonitorCommand::TraceEvent));
    assert(service.TxData()[8] == 2u);
    service.TxConsumed();
    rm_studio::TraceRecorder::Global().SetEnabled(false);

    uint8_t subscribe[6]{};
    PutU32(subscribe, rm_studio::StableWatchId("gimbal", "pitch"));
    subscribe[4] = 100;
    subscribe[5] = 0;
    assert(RequestStatus(
               service,
               static_cast<uint8_t>(rm_studio::MonitorCommand::Subscribe), 3,
               subscribe, sizeof(subscribe)) == 0);
    assert(service.ActiveWatchCount() == 1);

    context.us = 10000;
    service.Poll();
    assert(service.TxReady());
    assert(service.TxData()[3] ==
           static_cast<uint8_t>(rm_studio::MonitorCommand::Sample));
    service.TxConsumed();

    context.ms = 1301;
    service.Poll();
    assert(!service.SessionActive());
    assert(service.ActiveWatchCount() == 0);
}
