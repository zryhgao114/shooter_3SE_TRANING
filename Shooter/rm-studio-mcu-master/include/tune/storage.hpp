// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#pragma once

#include <cstddef>
#include <cstdint>

namespace tune {

struct StorageBackend {
    void* ctx{nullptr};
    std::size_t slot_size{0};
    bool (*read)(void*, uint8_t, std::size_t, void*, std::size_t){nullptr};
    bool (*erase)(void*, uint8_t){nullptr};
    bool (*write)(void*, uint8_t, std::size_t, const void*, std::size_t){nullptr};
};

}  // namespace tune
