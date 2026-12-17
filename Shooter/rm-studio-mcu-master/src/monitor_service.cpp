// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#include "rm_studio/monitor_service.hpp"

#include <cstring>

namespace rm_studio {
namespace {

void PutU16(uint8_t*& cursor, uint16_t value) {
    *cursor++ = static_cast<uint8_t>(value & 0xFFu);
    *cursor++ = static_cast<uint8_t>(value >> 8);
}

void PutU32(uint8_t*& cursor, uint32_t value) {
    for (int i = 0; i < 4; ++i) {
        *cursor++ = static_cast<uint8_t>((value >> (8 * i)) & 0xFFu);
    }
}

uint16_t GetU16(const uint8_t* data) {
    return static_cast<uint16_t>(data[0]) |
           (static_cast<uint16_t>(data[1]) << 8);
}

uint32_t GetU32(const uint8_t* data) {
    return static_cast<uint32_t>(data[0]) |
           (static_cast<uint32_t>(data[1]) << 8) |
           (static_cast<uint32_t>(data[2]) << 16) |
           (static_cast<uint32_t>(data[3]) << 24);
}

uint8_t StringLength63(const char* text) {
    uint8_t length = 0;
    while (text != nullptr && text[length] != '\0' && length < 63) {
        ++length;
    }
    return length;
}

}  // namespace

void MonitorService::Reply(const MonitorFrameView& request, MonitorStatus status,
                           const uint8_t* payload, uint16_t payload_len) {
    uint8_t buffer[RM_STUDIO_TX_BUFFER - 12]{};
    buffer[0] = static_cast<uint8_t>(status);

    if (payload_len > 0 && payload != nullptr) {
        std::memcpy(buffer + 1, payload, payload_len);
    }

    tx_size_ = EncodeMonitorFrame(
        static_cast<uint8_t>(request.command | 0x80u), request.sequence, buffer,
        static_cast<uint16_t>(payload_len + 1u), tx_.data(), tx_.size());
    tx_ready_ = tx_size_ > 0;
}

void MonitorService::CloseSession() {
    session_active_ = false;
    subs_.Clear();
    TraceRecorder::Global().SetEnabled(false);
}

void MonitorService::Handle(const MonitorFrameView& frame) {
    if (tx_ready_) {
        return;
    }

    uint8_t buffer[RM_STUDIO_TX_BUFFER - 16]{};
    uint8_t* cursor = buffer;
    const auto command = static_cast<MonitorCommand>(frame.command);
    const uint32_t now_ms = NowMs();

    if (command == MonitorCommand::Hello) {
        session_active_ = true;
        last_rx_ms_ = now_ms;
        ++session_id_;
        if (session_id_ == 0) {
            session_id_ = 1;
        }

        PutU32(cursor, session_id_);
        PutU16(cursor, static_cast<uint16_t>(timeout_ms_));
        Reply(frame, MonitorStatus::Ok, buffer,
              static_cast<uint16_t>(cursor - buffer));
        return;
    }

    if (!session_active_) {
        Reply(frame, MonitorStatus::SessionRequired);
        return;
    }

    last_rx_ms_ = now_ms;

    switch (command) {
        case MonitorCommand::Heartbeat:
            PutU32(cursor, session_id_);
            Reply(frame, MonitorStatus::Ok, buffer,
                  static_cast<uint16_t>(cursor - buffer));
            return;

        case MonitorCommand::GetInfo: {
            PutU16(cursor, 1);
            PutU16(cursor, static_cast<uint16_t>(registry_.Count()));
            *cursor++ = static_cast<uint8_t>(subs_.Count());
            *cursor++ = TraceRecorder::Global().Enabled() ? 1u : 0u;
            PutU32(cursor, budget_.MaxBps());
            PutU32(cursor, subs_.EstimatedBytesPerSecond());

            const uint8_t name_len = StringLength63(name_);
            *cursor++ = name_len;
            if (name_len > 0) {
                std::memcpy(cursor, name_, name_len);
                cursor += name_len;
            }

            Reply(frame, MonitorStatus::Ok, buffer,
                  static_cast<uint16_t>(cursor - buffer));
            return;
        }

        case MonitorCommand::CatalogPage: {
            if (frame.payload_len < 3) {
                Reply(frame, MonitorStatus::BadPayload);
                return;
            }

            const uint16_t start = GetU16(frame.payload);
            uint8_t requested = frame.payload[2];
            if (requested == 0 || requested > 10) {
                requested = 10;
            }

            PutU16(cursor, static_cast<uint16_t>(registry_.Count()));
            uint8_t* returned_count = cursor++;
            uint8_t returned = 0;

            for (std::size_t i = start;
                 i < registry_.Count() && returned < requested; ++i) {
                const WatchDescriptor* descriptor = registry_.At(i);
                if (descriptor == nullptr) {
                    continue;
                }

                const uint8_t group_len = StringLength63(descriptor->group);
                const uint8_t name_len = StringLength63(descriptor->name);
                const uint8_t unit_len = StringLength63(descriptor->unit);
                const std::size_t required =
                    4u + 1u + 2u + 2u + 3u + group_len + name_len + unit_len;

                if (static_cast<std::size_t>(cursor - buffer) + required >
                    sizeof(buffer)) {
                    break;
                }

                PutU32(cursor, descriptor->id);
                *cursor++ = static_cast<uint8_t>(descriptor->type);
                PutU16(cursor, descriptor->recommended_hz);
                PutU16(cursor, descriptor->max_hz);
                *cursor++ = group_len;
                *cursor++ = name_len;
                *cursor++ = unit_len;

                if (group_len > 0) {
                    std::memcpy(cursor, descriptor->group, group_len);
                    cursor += group_len;
                }
                if (name_len > 0) {
                    std::memcpy(cursor, descriptor->name, name_len);
                    cursor += name_len;
                }
                if (unit_len > 0) {
                    std::memcpy(cursor, descriptor->unit, unit_len);
                    cursor += unit_len;
                }
                ++returned;
            }

            *returned_count = returned;
            Reply(frame, MonitorStatus::Ok, buffer,
                  static_cast<uint16_t>(cursor - buffer));
            return;
        }

        case MonitorCommand::Subscribe: {
            if (frame.payload_len != 6) {
                Reply(frame, MonitorStatus::BadPayload);
                return;
            }

            const uint32_t id = GetU32(frame.payload);
            const uint16_t requested_hz = GetU16(frame.payload + 4);
            const WatchDescriptor* descriptor = registry_.Find(id);
            if (descriptor == nullptr) {
                Reply(frame, MonitorStatus::NotFound);
                return;
            }

            SubscriptionTable trial = subs_;
            uint8_t slot = 0;
            if (!trial.Subscribe(descriptor, requested_hz, NowUs(), &slot)) {
                ++stats_.subscription_rejects;
                Reply(frame, MonitorStatus::Busy);
                return;
            }

            if (!budget_.CanAdmit(trial.EstimatedBytesPerSecond())) {
                ++stats_.subscription_rejects;
                Reply(frame, MonitorStatus::Budget);
                return;
            }

            subs_ = trial;
            *cursor++ = slot;
            PutU16(cursor,
                   requested_hz > descriptor->max_hz ? descriptor->max_hz
                                                     : requested_hz);
            PutU32(cursor, subs_.EstimatedBytesPerSecond());
            Reply(frame, MonitorStatus::Ok, buffer,
                  static_cast<uint16_t>(cursor - buffer));
            return;
        }

        case MonitorCommand::Unsubscribe: {
            if (frame.payload_len != 4) {
                Reply(frame, MonitorStatus::BadPayload);
                return;
            }

            const bool removed = subs_.Unsubscribe(GetU32(frame.payload));
            Reply(frame, removed ? MonitorStatus::Ok : MonitorStatus::NotFound);
            return;
        }

        case MonitorCommand::ClearSubscriptions:
            subs_.Clear();
            Reply(frame, MonitorStatus::Ok);
            return;

        case MonitorCommand::GetStats:
            PutU32(cursor, stats_.tx_bytes);
            PutU32(cursor, stats_.rx_bytes);
            PutU32(cursor, stats_.sample_frames);
            PutU32(cursor, stats_.dropped_frames);
            PutU32(cursor, stats_.trace_events);
            PutU32(cursor,
                   stats_.dropped_trace + TraceRecorder::Global().Dropped());
            PutU32(cursor, stats_.subscription_rejects);
            PutU32(cursor, subs_.EstimatedBytesPerSecond());
            Reply(frame, MonitorStatus::Ok, buffer,
                  static_cast<uint16_t>(cursor - buffer));
            return;

        case MonitorCommand::TraceEnable:
            if (frame.payload_len < 1) {
                Reply(frame, MonitorStatus::BadPayload);
                return;
            }
            TraceRecorder::Global().SetEnabled(frame.payload[0] != 0);
            Reply(frame, MonitorStatus::Ok);
            return;

        case MonitorCommand::TraceClear:
            TraceRecorder::Global().Clear();
            Reply(frame, MonitorStatus::Ok);
            return;

        case MonitorCommand::RuntimeTasks: {
            if (!RuntimeAvailable(runtime_)) {
                Reply(frame, MonitorStatus::NotFound);
                return;
            }

            uint16_t start = 0;
            uint8_t requested = 7;
            if (frame.payload_len != 0) {
                if (frame.payload_len != 3) {
                    Reply(frame, MonitorStatus::BadPayload);
                    return;
                }
                start = GetU16(frame.payload);
                requested = frame.payload[2];
                if (requested == 0 || requested > 7) {
                    requested = 7;
                }
            }

            RuntimeTaskInfo tasks[7]{};
            uint8_t returned = 0;
            uint16_t total_tasks = 0;
            uint32_t total_runtime = 0;
            if (!runtime_.snapshot_page(runtime_.ctx, start, requested, tasks,
                                        &returned, &total_tasks,
                                        &total_runtime)) {
                Reply(frame, MonitorStatus::Busy);
                return;
            }

            PutU16(cursor, total_tasks);
            *cursor++ = returned;
            PutU32(cursor, total_runtime);

            for (uint8_t i = 0; i < returned; ++i) {
                const RuntimeTaskInfo& task = tasks[i];
                const uint8_t name_len = StringLength63(task.name);
                const std::size_t required =
                    4u + 4u + 2u + 1u + 1u + 1u + name_len;
                if (static_cast<std::size_t>(cursor - buffer) + required >
                    sizeof(buffer)) {
                    break;
                }
                PutU32(cursor, task.id);
                PutU32(cursor, task.runtime_counter);
                PutU16(cursor, task.stack_free_bytes);
                *cursor++ = task.priority;
                *cursor++ = static_cast<uint8_t>(task.state);
                *cursor++ = name_len;
                if (name_len > 0) {
                    std::memcpy(cursor, task.name, name_len);
                    cursor += name_len;
                }
            }

            Reply(frame, MonitorStatus::Ok, buffer,
                  static_cast<uint16_t>(cursor - buffer));
            return;
        }

        case MonitorCommand::TraceCatalogPage: {
            uint16_t start = 0;
            uint8_t requested = 4;
            if (frame.payload_len != 0) {
                if (frame.payload_len != 3) {
                    Reply(frame, MonitorStatus::BadPayload);
                    return;
                }
                start = GetU16(frame.payload);
                requested = frame.payload[2];
                if (requested == 0 || requested > 4) {
                    requested = 4;
                }
            }

            PutU16(cursor, static_cast<uint16_t>(trace_registry_.Count()));
            uint8_t* returned_count = cursor++;
            uint8_t returned = 0;

            for (std::size_t i = start;
                 i < trace_registry_.Count() && returned < requested; ++i) {
                const TraceDescriptor* descriptor = trace_registry_.At(i);
                if (descriptor == nullptr || descriptor->name == nullptr) {
                    continue;
                }
                const uint8_t name_len = StringLength63(descriptor->name);
                const std::size_t required = 4u + 1u + name_len;
                if (static_cast<std::size_t>(cursor - buffer) + required >
                    sizeof(buffer)) {
                    break;
                }
                PutU32(cursor, descriptor->id);
                *cursor++ = name_len;
                if (name_len > 0) {
                    std::memcpy(cursor, descriptor->name, name_len);
                    cursor += name_len;
                }
                ++returned;
            }

            *returned_count = returned;
            Reply(frame, MonitorStatus::Ok, buffer,
                  static_cast<uint16_t>(cursor - buffer));
            return;
        }

        case MonitorCommand::Goodbye:
            CloseSession();
            Reply(frame, MonitorStatus::Ok);
            return;

        default:
            Reply(frame, MonitorStatus::BadCommand);
            return;
    }
}

bool MonitorService::EmitSamples(uint32_t now_us) {
    if (tx_ready_ || subs_.Count() == 0) {
        return false;
    }

    uint8_t buffer[RM_STUDIO_TX_BUFFER - 12]{};
    uint8_t* cursor = buffer;
    uint8_t* count = cursor++;
    *count = 0;
    PutU32(cursor, now_us);

    for (std::size_t i = 0; i < kMaxActiveWatch; ++i) {
        ActiveWatch* subscription = subs_.At(i);
        if (subscription == nullptr || !subscription->active ||
            subscription->desc == nullptr ||
            static_cast<int32_t>(now_us - subscription->next_due_us) < 0) {
            continue;
        }

        WatchValue value{};
        if (!WatchRegistry::Read(*subscription->desc, &value)) {
            continue;
        }

        constexpr std::size_t kSampleBytes = 1u + 1u + 8u;
        if (static_cast<std::size_t>(cursor - buffer) + kSampleBytes >
            sizeof(buffer)) {
            break;
        }

        *cursor++ = subscription->slot;
        *cursor++ = static_cast<uint8_t>(subscription->desc->type);
        std::memcpy(cursor, value.raw, sizeof(value.raw));
        cursor += sizeof(value.raw);
        ++(*count);

        do {
            subscription->next_due_us += subscription->period_us;
        } while (static_cast<int32_t>(now_us - subscription->next_due_us) >= 0);
    }

    if (*count == 0) {
        return false;
    }

    tx_size_ = EncodeMonitorFrame(
        static_cast<uint8_t>(MonitorCommand::Sample), async_seq_++, buffer,
        static_cast<uint16_t>(cursor - buffer), tx_.data(), tx_.size());
    if (tx_size_ == 0) {
        ++stats_.dropped_frames;
        return false;
    }

    tx_ready_ = true;
    ++stats_.sample_frames;
    return true;
}

bool MonitorService::EmitTrace() {
    if (tx_ready_ || !TraceRecorder::Global().Enabled()) {
        return false;
    }

    // Batch a few fixed-size trace records into one async frame.  Trace is an
    // opt-in diagnostic path; batching keeps UART/CRC overhead small while the
    // control-side probe remains only timestamp + fixed-ring write.
    constexpr uint8_t kMaxBatch = 8u;
    uint8_t buffer[1u + kMaxBatch * 13u]{};
    uint8_t* cursor = buffer;
    uint8_t* count = cursor++;
    *count = 0u;

    TraceEvent event{};
    while (*count < kMaxBatch && TraceRecorder::Global().Pop(&event)) {
        PutU32(cursor, event.timestamp_us);
        PutU32(cursor, event.id);
        PutU32(cursor, event.value);
        *cursor++ = static_cast<uint8_t>(event.kind);
        ++(*count);
    }

    if (*count == 0u) {
        return false;
    }

    tx_size_ = EncodeMonitorFrame(
        static_cast<uint8_t>(MonitorCommand::TraceEvent), async_seq_++, buffer,
        static_cast<uint16_t>(cursor - buffer), tx_.data(), tx_.size());
    if (tx_size_ == 0) {
        stats_.dropped_trace += *count;
        return false;
    }

    tx_ready_ = true;
    stats_.trace_events += *count;
    return true;
}

void MonitorService::Poll() {
    if (session_active_ &&
        static_cast<uint32_t>(NowMs() - last_rx_ms_) > timeout_ms_) {
        CloseSession();
        return;
    }

    if (!session_active_ || tx_ready_) {
        return;
    }

    if (EmitTrace()) {
        return;
    }

    (void)EmitSamples(NowUs());
}

}  // namespace rm_studio
