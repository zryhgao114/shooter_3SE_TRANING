// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#pragma once

#include <cstdint>

#include "rm_studio/config.hpp"

namespace rm_studio {

struct RuntimeStats {
    uint32_t tx_bytes{0};
    uint32_t rx_bytes{0};
    uint32_t sample_frames{0};
    uint32_t dropped_frames{0};
    uint32_t trace_events{0};
    uint32_t dropped_trace{0};
    uint32_t subscription_rejects{0};
};

class Budget {
 public:
    explicit Budget(uint32_t max_bps = kDefaultBudgetBps) : max_bps_(max_bps) {}

    bool CanAdmit(uint32_t estimated_bps) const {
        return estimated_bps <= max_bps_;
    }

    uint32_t MaxBps() const { return max_bps_; }

    void SetMaxBps(uint32_t value) { max_bps_ = value != 0u ? value : 1u; }

 private:
    uint32_t max_bps_;
};

}  // namespace rm_studio
