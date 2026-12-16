// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#include "tune/service.hpp"

#include <cmath>
#include <cstring>

namespace tune {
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

void PutF32(uint8_t*& cursor, float value) {
    std::memcpy(cursor, &value, sizeof(value));
    cursor += sizeof(value);
}

uint8_t StringLength255(const char* text) {
    if (text == nullptr) {
        return 0;
    }

    std::size_t length = 0;
    while (text[length] != '\0' && length < 255) {
        ++length;
    }
    return static_cast<uint8_t>(length);
}

}  // namespace

void Service::Reply(const FrameView& request, Status status,
                    const uint8_t* payload, uint16_t payload_len) {
    uint8_t buffer[kMaxFrame - 12]{};
    buffer[0] = static_cast<uint8_t>(status);

    if (payload_len > 0 && payload != nullptr) {
        std::memcpy(buffer + 1, payload, payload_len);
    }

    tx_size_ = EncodeFrame(
        static_cast<uint8_t>(request.command | 0x80u), request.sequence, buffer,
        static_cast<uint16_t>(payload_len + 1u), tx_.data(), tx_.size());
    tx_ready_ = tx_size_ > 0;
}

bool Service::WriteAllowed(const ParamDescriptor& param,
                           VehicleState state) const {
    if (param.policy == WritePolicy::ReadOnly || state == VehicleState::Fault) {
        return false;
    }

    if (param.policy == WritePolicy::Live) {
        return true;
    }

    if (param.policy == WritePolicy::SafeOnly) {
        return state == VehicleState::Kill || state == VehicleState::Safe;
    }

    if (param.policy == WritePolicy::KillOnly) {
        return state == VehicleState::Kill;
    }

    return false;
}

void Service::Poll() {
    if (session_.PollTimeout(Now())) {
        config_.DiscardSession();
    }
}

void Service::Handle(const FrameView& frame) {
    if (tx_ready_) {
        return;
    }

    uint8_t payload[kMaxFrame - 16]{};
    uint8_t* cursor = payload;
    const auto command = static_cast<Command>(frame.command);
    const uint32_t now = Now();

    if (command == Command::Hello) {
        const uint32_t session_id = session_.Open(now);
        PutU32(cursor, session_id);
        PutU16(cursor, static_cast<uint16_t>(session_.TimeoutMs()));
        Reply(frame, Status::Ok, payload,
              static_cast<uint16_t>(cursor - payload));
        return;
    }

    if (!session_.Active()) {
        Reply(frame, Status::SessionRequired);
        return;
    }

    session_.Touch(now);

    switch (command) {
        case Command::Heartbeat:
            PutU32(cursor, session_.Id());
            Reply(frame, Status::Ok, payload,
                  static_cast<uint16_t>(cursor - payload));
            return;

        case Command::GetInfo: {
            PutU16(cursor, kSchemaVersion);
            PutU16(cursor, kStoreFormatVersion);
            PutU16(cursor, config_.Params().FactorySignature());
            PutU16(cursor, static_cast<uint16_t>(session_.TimeoutMs()));
            PutU32(cursor, config_.Generation());
            PutU16(cursor, static_cast<uint16_t>(config_.Params().Count()));
            *cursor++ = config_.Dirty() ? 1u : 0u;
            *cursor++ = static_cast<uint8_t>(
                config_.ActiveSlot() < 0 ? 0xFF : config_.ActiveSlot());
            *cursor++ = session_.Active() ? 1u : 0u;
            *cursor++ = static_cast<uint8_t>(State());
            PutU32(cursor, config_.GuardViolations());

            const uint8_t name_len = StringLength255(name_);
            *cursor++ = name_len;
            if (name_len > 0) {
                std::memcpy(cursor, name_, name_len);
                cursor += name_len;
            }

            Reply(frame, Status::Ok, payload,
                  static_cast<uint16_t>(cursor - payload));
            return;
        }

        case Command::CatalogPage: {
            if (frame.payload_len < 3) {
                Reply(frame, Status::BadPayload);
                return;
            }

            const uint16_t start = GetU16(frame.payload);
            uint8_t requested = frame.payload[2];
            if (requested == 0 || requested > 8) {
                requested = 8;
            }

            PutU16(cursor, static_cast<uint16_t>(config_.Params().Count()));
            uint8_t* returned_count = cursor++;
            uint8_t returned = 0;

            for (std::size_t i = start;
                 i < config_.Params().Count() && returned < requested; ++i) {
                const ParamDescriptor* param = config_.Params().At(i);
                if (param == nullptr) {
                    continue;
                }

                const uint8_t component_len = StringLength255(param->component);
                const uint8_t name_len = StringLength255(param->name);
                const uint8_t unit_len = StringLength255(param->unit);
                const std::size_t required =
                    4u + 1u + 1u + 1u + 1u + 1u + 1u + 1u + 16u + 2u +
                    8u + component_len + name_len + unit_len;

                if (static_cast<std::size_t>(cursor - payload) + required >
                    sizeof(payload)) {
                    break;
                }

                PutU32(cursor, param->id);
                *cursor++ = static_cast<uint8_t>(param->type);
                *cursor++ = param->flags;
                *cursor++ = static_cast<uint8_t>(param->policy);
                *cursor++ = component_len;
                *cursor++ = name_len;
                *cursor++ = unit_len;
                *cursor++ = 0;
                PutF32(cursor, param->min_value);
                PutF32(cursor, param->max_value);
                PutF32(cursor, param->step);
                PutF32(cursor, param->max_step);
                PutU16(cursor, config_.Params().FactoryFingerprint(*param));

                uint8_t value_bytes[8]{};
                EncodeValue8(param->factory, value_bytes);
                std::memcpy(cursor, value_bytes, sizeof(value_bytes));
                cursor += sizeof(value_bytes);

                if (component_len > 0) {
                    std::memcpy(cursor, param->component, component_len);
                    cursor += component_len;
                }
                if (name_len > 0) {
                    std::memcpy(cursor, param->name, name_len);
                    cursor += name_len;
                }
                if (unit_len > 0) {
                    std::memcpy(cursor, param->unit, unit_len);
                    cursor += unit_len;
                }
                ++returned;
            }

            *returned_count = returned;
            Reply(frame, Status::Ok, payload,
                  static_cast<uint16_t>(cursor - payload));
            return;
        }

        case Command::ReadParam: {
            if (frame.payload_len != 4) {
                Reply(frame, Status::BadPayload);
                return;
            }

            const uint32_t id = GetU32(frame.payload);
            Value current{};
            Value saved{};
            const ParamDescriptor* param = config_.Params().Find(id);
            if (param == nullptr || !config_.Params().Read(id, &current) ||
                !config_.ReadCommitted(id, &saved)) {
                Reply(frame, Status::NotFound);
                return;
            }

            PutU32(cursor, id);
            *cursor++ = static_cast<uint8_t>(current.type);
            *cursor++ = 0;
            *cursor++ = 0;
            *cursor++ = 0;

            uint8_t value_bytes[8]{};
            EncodeValue8(current, value_bytes);
            std::memcpy(cursor, value_bytes, sizeof(value_bytes));
            cursor += sizeof(value_bytes);
            EncodeValue8(saved, value_bytes);
            std::memcpy(cursor, value_bytes, sizeof(value_bytes));
            cursor += sizeof(value_bytes);

            Reply(frame, Status::Ok, payload,
                  static_cast<uint16_t>(cursor - payload));
            return;
        }

        case Command::WriteParam: {
            if (frame.payload_len != 16) {
                Reply(frame, Status::BadPayload);
                return;
            }

            const uint32_t id = GetU32(frame.payload);
            const ParamDescriptor* param = config_.Params().Find(id);
            if (param == nullptr) {
                Reply(frame, Status::NotFound);
                return;
            }

            if (param->policy == WritePolicy::ReadOnly) {
                Reply(frame, Status::ReadOnly);
                return;
            }

            if (!WriteAllowed(*param, State())) {
                Reply(frame, Status::StateDenied);
                return;
            }

            const ParamType type = static_cast<ParamType>(frame.payload[4]);
            if (type != param->type) {
                Reply(frame, Status::BadPayload);
                return;
            }

            Value value{};
            Value current{};
            if (!DecodeValue8(type, frame.payload + 8, &value) ||
                !config_.Params().Read(id, &current)) {
                Reply(frame, Status::Range);
                return;
            }

            if (!config_.Params().ValidateValue(*param, value, nullptr)) {
                Reply(frame, Status::Range);
                return;
            }

            if (param->max_step > 0.0f &&
                std::fabs(ToDouble(value) - ToDouble(current)) >
                    param->max_step) {
                Reply(frame, Status::StepTooLarge);
                return;
            }

            if (!config_.WriteSession(id, value, true)) {
                Reply(frame, Status::Range);
                return;
            }

            Reply(frame, Status::Ok);
            return;
        }

        case Command::Save:
            if (State() != VehicleState::Kill && State() != VehicleState::Safe) {
                Reply(frame, Status::StateDenied);
                return;
            }
            Reply(frame,
                  config_.SaveSession() ? Status::Ok : Status::Validation);
            return;

        case Command::Discard:
            config_.DiscardSession();
            Reply(frame, Status::Ok);
            return;

        case Command::ResetFactory:
            if (State() != VehicleState::Kill && State() != VehicleState::Safe) {
                Reply(frame, Status::StateDenied);
                return;
            }
            Reply(frame, config_.ResetFactoryAndSave() ? Status::Ok
                                                       : Status::Storage);
            return;

        case Command::GetStatus: {
            PutU32(cursor, config_.Generation());
            *cursor++ = config_.Dirty() ? 1u : 0u;
            *cursor++ = static_cast<uint8_t>(
                config_.ActiveSlot() < 0 ? 0xFF : config_.ActiveSlot());
            *cursor++ = session_.Active() ? 1u : 0u;
            *cursor++ = static_cast<uint8_t>(State());

            const uint32_t age_ms = session_.AgeMs(now);
            PutU16(cursor, static_cast<uint16_t>(
                               age_ms > 0xFFFFu ? 0xFFFFu : age_ms));
            PutU16(cursor, static_cast<uint16_t>(session_.TimeoutMs()));
            PutU32(cursor, config_.GuardViolations());

            Reply(frame, Status::Ok, payload,
                  static_cast<uint16_t>(cursor - payload));
            return;
        }

        case Command::Goodbye:
            config_.DiscardSession();
            session_.Close();
            Reply(frame, Status::Ok);
            return;

        default:
            Reply(frame, Status::BadCommand);
            return;
    }
}

}  // namespace tune
