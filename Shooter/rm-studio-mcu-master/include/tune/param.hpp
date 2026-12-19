// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#pragma once

#include <cstdint>

#include "tune/value.hpp"

namespace tune {

enum ParamFlags : uint8_t {
    kReadable = 1u << 0,
    kPersistent = 1u << 1,
    kLegacyMutableBinding = 1u << 2,
};

enum class WritePolicy : uint8_t {
    Live = 0,
    SafeOnly = 1,
    KillOnly = 2,
    ReadOnly = 3,
};

enum class VehicleState : uint8_t {
    Kill = 0,
    Safe = 1,
    Armed = 2,
    Running = 3,
    Fault = 4,
};

using ApplyFn = void (*)(uint32_t id, void* context);

struct ParamDescriptor {
    uint32_t id{0};
    const char* component{nullptr};
    const char* name{nullptr};
    const char* unit{nullptr};
    ParamType type{ParamType::F32};
    uint8_t flags{kReadable | kPersistent};
    WritePolicy policy{WritePolicy::Live};
    uint8_t reserved{0};
    void* value_ptr{nullptr};
    Value factory{};
    float min_value{0};
    float max_value{0};
    float step{0};
    float max_step{0};  // 0 = no single-write delta limit.
    ApplyFn apply{nullptr};
    void* apply_ctx{nullptr};
};

constexpr uint32_t StableIdChars(uint32_t hash, const char* text) {
    return *text != '\0'
               ? StableIdChars(
                     (hash ^ static_cast<uint8_t>(*text)) * 16777619u,
                     text + 1)
               : hash;
}

constexpr uint32_t StableId(const char* component, const char* name) {
    const uint32_t component_hash = StableIdChars(2166136261u, component);
    const uint32_t dotted_hash =
        (component_hash ^ static_cast<uint8_t>('.')) * 16777619u;
    return StableIdChars(dotted_hash, name);
}

constexpr ParamDescriptor F32(uint32_t id, const char* component,
                              const char* name, const char* unit, float* ptr,
                              float factory, float min_value, float max_value,
                              float step, WritePolicy policy,
                              float max_step = 0,
                              ApplyFn apply = nullptr, void* context = nullptr) {
    return ParamDescriptor{
        id,
        component,
        name,
        unit,
        ParamType::F32,
        static_cast<uint8_t>(kReadable | kPersistent | kLegacyMutableBinding),
        policy,
        0,
        ptr,
        Value::F32(factory),
        min_value,
        max_value,
        step,
        max_step,
        apply,
        context,
    };
}

constexpr ParamDescriptor I32(uint32_t id, const char* component,
                              const char* name, const char* unit, int32_t* ptr,
                              int32_t factory, float min_value, float max_value,
                              float step, WritePolicy policy,
                              float max_step = 0,
                              ApplyFn apply = nullptr, void* context = nullptr) {
    return ParamDescriptor{
        id,
        component,
        name,
        unit,
        ParamType::I32,
        static_cast<uint8_t>(kReadable | kPersistent | kLegacyMutableBinding),
        policy,
        0,
        ptr,
        Value::I32(factory),
        min_value,
        max_value,
        step,
        max_step,
        apply,
        context,
    };
}

constexpr ParamDescriptor U32(uint32_t id, const char* component,
                              const char* name, const char* unit, uint32_t* ptr,
                              uint32_t factory, float min_value, float max_value,
                              float step, WritePolicy policy,
                              float max_step = 0,
                              ApplyFn apply = nullptr, void* context = nullptr) {
    return ParamDescriptor{
        id,
        component,
        name,
        unit,
        ParamType::U32,
        static_cast<uint8_t>(kReadable | kPersistent | kLegacyMutableBinding),
        policy,
        0,
        ptr,
        Value::U32(factory),
        min_value,
        max_value,
        step,
        max_step,
        apply,
        context,
    };
}

constexpr ParamDescriptor Bool(uint32_t id, const char* component,
                               const char* name, bool* ptr, bool factory,
                               WritePolicy policy, ApplyFn apply = nullptr,
                               void* context = nullptr) {
    return ParamDescriptor{
        id,
        component,
        name,
        "",
        ParamType::Bool,
        static_cast<uint8_t>(kReadable | kPersistent | kLegacyMutableBinding),
        policy,
        0,
        ptr,
        Value::Bool(factory),
        0,
        1,
        1,
        1,
        apply,
        context,
    };
}

}  // namespace tune
