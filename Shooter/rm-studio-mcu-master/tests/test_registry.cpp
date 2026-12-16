// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#include <cassert>
#include "tune/registry.hpp"

int main() {
    const auto registry = tune::Registry::FromLinker();
    assert(registry.Count() == 4u);
    const auto* p = registry.Find(tune::StableId("pitch_angle", "kp"));
    assert(p != nullptr);
    assert(p->policy == tune::WritePolicy::Live);
    assert(registry.FactoryFingerprint(*p) != 0u);
}
