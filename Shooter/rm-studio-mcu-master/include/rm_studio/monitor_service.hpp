// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "rm_studio/budget.hpp"
#include "rm_studio/monitor_frame.hpp"
#include "rm_studio/io.hpp"
#include "rm_studio/runtime.hpp"
#include "rm_studio/trace.hpp"
#include "rm_studio/watch.hpp"

namespace rm_studio {

enum class MonitorCommand : uint8_t {
    Hello = 0x01,
    Heartbeat = 0x02,
    GetInfo = 0x03,
    CatalogPage = 0x04,
    Subscribe = 0x05,
    Unsubscribe = 0x06,
    ClearSubscriptions = 0x07,
    GetStats = 0x08,
    TraceEnable = 0x10,
    TraceClear = 0x11,
    Goodbye = 0x12,
    RuntimeTasks = 0x20,
    TraceCatalogPage = 0x21,
    Sample = 0x40,
    TraceEvent = 0x41,
};

enum class MonitorStatus : uint8_t {
    Ok = 0,
    BadCommand = 1,
    BadPayload = 2,
    NotFound = 3,
    Busy = 4,
    SessionRequired = 5,
    Budget = 6,
};

class MonitorService {
 public:
    MonitorService(const char* name, WatchRegistry registry, Clock clock,
                   uint32_t timeout_ms = kHeartbeatTimeoutMs,
                   RuntimeProvider runtime = {})
        : name_(name),
          registry_(registry),
          trace_registry_(TraceRegistry::FromLinker()),
          clock_(clock),
          runtime_(runtime),
          timeout_ms_(timeout_ms) {}

    void OnRxBytes(const uint8_t* data, std::size_t len) {
        parser_.Consume(data, len, &MonitorService::Thunk, this);
        stats_.rx_bytes += static_cast<uint32_t>(len);
    }

    void Poll();

    bool TxReady() const { return tx_ready_; }
    const uint8_t* TxData() const { return tx_.data(); }
    std::size_t TxSize() const { return tx_size_; }

    void TxConsumed() {
        stats_.tx_bytes += static_cast<uint32_t>(tx_size_);
        tx_ready_ = false;
        tx_size_ = 0;
    }

    bool SessionActive() const { return session_active_; }
    std::size_t ActiveWatchCount() const { return subs_.Count(); }
    bool IsWatchActive(uint32_t id) const { return subs_.Contains(id); }

    uint32_t RecommendedWaitMs() const {
        if (!session_active_) {
            return 0xFFFFFFFFu;
        }

        const uint32_t now_ms = NowMs();
        const uint32_t age_ms = static_cast<uint32_t>(now_ms - last_rx_ms_);
        const uint32_t timeout_wait =
            age_ms >= timeout_ms_ ? 1u : (timeout_ms_ - age_ms);
        uint32_t wait_ms = timeout_wait != 0u ? timeout_wait : 1u;

        if (TraceRecorder::Global().Enabled() && wait_ms > 2u) {
            wait_ms = 2u;
        }

        if (subs_.Count() > 0) {
            const uint32_t sample_wait =
                subs_.RecommendedWaitMs(NowUs(), wait_ms);
            if (sample_wait < wait_ms) {
                wait_ms = sample_wait;
            }
        }

        return wait_ms != 0u ? wait_ms : 1u;
    }

    const RuntimeStats& Stats() const { return stats_; }
    void SetBudgetBps(uint32_t budget_bps) { budget_.SetMaxBps(budget_bps); }

 private:
    static void Thunk(const MonitorFrameView& frame, void* context) {
        static_cast<MonitorService*>(context)->Handle(frame);
    }

    void Handle(const MonitorFrameView& frame);
    void Reply(const MonitorFrameView& request, MonitorStatus status,
               const uint8_t* payload = nullptr, uint16_t payload_len = 0);
    bool EmitSamples(uint32_t now_us);
    bool EmitTrace();

    uint32_t NowMs() const { return rm_studio::NowMs(clock_); }
    uint32_t NowUs() const { return rm_studio::NowUs(clock_); }
    void CloseSession();

    const char* name_;
    WatchRegistry registry_;
    TraceRegistry trace_registry_;
    Clock clock_;
    RuntimeProvider runtime_{};
    Budget budget_{};
    SubscriptionTable subs_{};
    RuntimeStats stats_{};
    MonitorFrameParser parser_{};
    std::array<uint8_t, RM_STUDIO_TX_BUFFER> tx_{};
    std::size_t tx_size_{0};
    bool tx_ready_{false};
    bool session_active_{false};
    uint32_t session_id_{0};
    uint32_t last_rx_ms_{0};
    uint32_t timeout_ms_{0};
    uint16_t async_seq_{1};
};

}  // namespace rm_studio
