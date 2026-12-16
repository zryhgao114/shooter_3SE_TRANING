// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#pragma once

#include <cstdint>

namespace tune {

class Session {
 public:
    explicit Session(uint32_t timeout_ms = 1200) : timeout_ms_(timeout_ms) {}

    uint32_t Open(uint32_t now_ms) {
        active_ = true;
        last_rx_ms_ = now_ms;
        ++session_id_;
        if (session_id_ == 0) {
            session_id_ = 1;
        }
        return session_id_;
    }

    void Touch(uint32_t now_ms) {
        if (active_) {
            last_rx_ms_ = now_ms;
        }
    }

    void Close() { active_ = false; }

    bool PollTimeout(uint32_t now_ms) {
        if (active_ &&
            static_cast<uint32_t>(now_ms - last_rx_ms_) > timeout_ms_) {
            active_ = false;
            return true;
        }
        return false;
    }

    bool Active() const { return active_; }
    uint32_t Id() const { return session_id_; }
    uint32_t TimeoutMs() const { return timeout_ms_; }

    uint32_t AgeMs(uint32_t now_ms) const {
        return active_ ? static_cast<uint32_t>(now_ms - last_rx_ms_)
                       : 0xFFFFFFFFu;
    }

 private:
    uint32_t timeout_ms_{1200};
    uint32_t last_rx_ms_{0};
    uint32_t session_id_{0};
    bool active_{false};
};

}  // namespace tune
