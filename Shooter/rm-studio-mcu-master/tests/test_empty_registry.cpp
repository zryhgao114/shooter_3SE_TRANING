// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#include <cassert>
#include "rm_studio/watch.hpp"
#include "rm_studio/trace.hpp"
#include "tune/registry.hpp"

int main() {
    assert(tune::Registry::FromLinker().Count() == 0u);
    assert(rm_studio::WatchRegistry::FromLinker().Count() == 0u);
    assert(rm_studio::TraceRegistry::FromLinker().Count() == 0u);
}
