// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#include "rm_studio/studio_runtime.hpp"

#include "tune/service.hpp"

namespace rm_studio {

bool StudioRuntime::HasPendingTx() const {
    return monitor_.TxReady() || (tune_ != nullptr && tune_->TxReady());
}

void StudioRuntime::ProcessOneSlice() {
    // A single UART IDLE wake can commit more bytes than rx_ can hold. Drain
    // the software RX ring in bounded chunks so unread bytes cannot become
    // stranded waiting for an interrupt that will never arrive. The adapter
    // used by XuanShu has a ~2 KiB ring, so 16 x 256 bytes is ample headroom.
    constexpr std::size_t kMaxRxChunksPerSlice = 16;
    if (transport_.try_read != nullptr) {
        for (std::size_t chunk = 0; chunk < kMaxRxChunksPerSlice; ++chunk) {
            const int32_t received =
                transport_.try_read(transport_.ctx, rx_, sizeof(rx_));
            if (received <= 0) {
                break;
            }

            monitor_.OnRxBytes(rx_, static_cast<std::size_t>(received));
            if (tune_ != nullptr) {
                tune_->OnRxBytes(rx_, static_cast<std::size_t>(received));
            }

            if (received < static_cast<int32_t>(sizeof(rx_))) {
                break;
            }
        }
    }

    if (tune_ != nullptr) {
        tune_->Poll();
    }
    monitor_.Poll();

    // Tune responses have priority, but do not return early: a Tune response
    // and a Monitor response can become ready from the same UART burst. BSP
    // UART TX is already non-blocking/buffered, so queue both when possible.
    if (tune_ != nullptr && tune_->TxReady() &&
        transport_.try_write != nullptr) {
        const int32_t written = transport_.try_write(
            transport_.ctx, tune_->TxData(), tune_->TxSize());
        if (written == static_cast<int32_t>(tune_->TxSize())) {
            tune_->TxConsumed();
        }
    }

    if (monitor_.TxReady() && transport_.try_write != nullptr) {
        const int32_t written = transport_.try_write(
            transport_.ctx, monitor_.TxData(), monitor_.TxSize());
        if (written == static_cast<int32_t>(monitor_.TxSize())) {
            monitor_.TxConsumed();
        }
    }
}

}  // namespace rm_studio
