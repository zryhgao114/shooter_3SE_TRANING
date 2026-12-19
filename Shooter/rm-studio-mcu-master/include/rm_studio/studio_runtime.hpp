// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#pragma once

#include <cstddef>
#include <cstdint>

#include "rm_studio/monitor_service.hpp"
#include "rm_studio/io.hpp"

namespace tune {
class Service;
}  // namespace tune

namespace rm_studio {

// Thin cooperative runtime. Platform/RTOS code owns the low-priority task and
// calls ProcessOneSlice() only when transport work exists or an active stream
// is subscribed.
class StudioRuntime {
 public:
    StudioRuntime(Transport transport, MonitorService& monitor,
                  tune::Service* tune_service = nullptr)
        : transport_(transport), monitor_(monitor), tune_(tune_service) {}

    void ProcessOneSlice();

    bool HasBackgroundWork() const {
        return monitor_.SessionActive() && monitor_.ActiveWatchCount() > 0;
    }

    bool HasPendingTx() const;

 private:
    Transport transport_;
    MonitorService& monitor_;
    tune::Service* tune_{nullptr};
    uint8_t rx_[RM_STUDIO_RX_BUFFER]{};
};

}  // namespace rm_studio
