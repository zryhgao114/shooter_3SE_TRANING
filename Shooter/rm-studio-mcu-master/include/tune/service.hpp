// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "tune/config_store.hpp"
#include "tune/frame.hpp"
#include "tune/session.hpp"

namespace tune {

enum class Command : uint8_t {
    Hello = 0x01,
    Heartbeat = 0x02,
    GetInfo = 0x03,
    CatalogPage = 0x04,
    ReadParam = 0x05,
    WriteParam = 0x06,
    Save = 0x07,
    Discard = 0x08,
    ResetFactory = 0x09,
    GetStatus = 0x0A,
    Goodbye = 0x0B,
};

enum class Status : uint8_t {
    Ok = 0,
    BadCommand = 1,
    BadPayload = 2,
    NotFound = 3,
    ReadOnly = 4,
    Range = 5,
    Storage = 6,
    Busy = 7,
    SessionRequired = 8,
    StateDenied = 9,
    StepTooLarge = 10,
    Validation = 11,
};

using NowMsFn = uint32_t (*)(void*);
using VehicleStateFn = VehicleState (*)(void*);

struct RuntimeHooks {
    NowMsFn now_ms{nullptr};
    VehicleStateFn vehicle_state{nullptr};
    void* ctx{nullptr};
};

class Service {
 public:
    Service(const char* name, ConfigStore& config, RuntimeHooks hooks,
            uint32_t timeout_ms = kDefaultHeartbeatTimeoutMs)
        : name_(name),
          config_(config),
          hooks_(hooks),
          session_(timeout_ms) {}

    void OnRxBytes(const uint8_t* data, std::size_t len) {
        parser_.Consume(data, len, &Service::Thunk, this);
    }

    void Poll();

    bool TxReady() const { return tx_ready_; }
    const uint8_t* TxData() const { return tx_.data(); }
    std::size_t TxSize() const { return tx_size_; }

    void TxConsumed() {
        tx_ready_ = false;
        tx_size_ = 0;
    }

    bool SessionActive() const { return session_.Active(); }
    uint32_t SessionId() const { return session_.Id(); }

    uint32_t RecommendedWaitMs() const {
        if (!session_.Active()) {
            return 0xFFFFFFFFu;
        }

        const uint32_t age_ms = session_.AgeMs(Now());
        const uint32_t timeout_ms = session_.TimeoutMs();
        if (age_ms >= timeout_ms) {
            return 1u;
        }

        const uint32_t remaining = timeout_ms - age_ms;
        return remaining != 0u ? remaining : 1u;
    }

 private:
    static void Thunk(const FrameView& frame, void* context) {
        static_cast<Service*>(context)->Handle(frame);
    }

    void Handle(const FrameView& frame);
    void Reply(const FrameView& request, Status status,
               const uint8_t* payload = nullptr, uint16_t payload_len = 0);
    bool WriteAllowed(const ParamDescriptor& param, VehicleState state) const;

    uint32_t Now() const {
        return hooks_.now_ms != nullptr ? hooks_.now_ms(hooks_.ctx) : 0u;
    }

    VehicleState State() const {
        return hooks_.vehicle_state != nullptr
                   ? hooks_.vehicle_state(hooks_.ctx)
                   : VehicleState::Kill;
    }

    const char* name_;
    ConfigStore& config_;
    RuntimeHooks hooks_{};
    Session session_;
    FrameParser parser_{};
    std::array<uint8_t, kMaxFrame> tx_{};
    std::size_t tx_size_{0};
    bool tx_ready_{false};
};

}  // namespace tune
