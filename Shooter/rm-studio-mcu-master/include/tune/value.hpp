// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#pragma once

#include <cmath>
#include <cstdint>
#include <cstring>

namespace tune {

enum class ParamType : uint8_t {
    F32 = 1,
    I32 = 2,
    U32 = 3,
    Bool = 4,
};

struct Value {
    ParamType type{ParamType::F32};
    union {
        float f32;
        int32_t i32;
        uint32_t u32;
        uint8_t boolean;
    } data{};

    static constexpr Value F32(float value) {
        Value out;
        out.type = ParamType::F32;
        out.data.f32 = value;
        return out;
    }

    static constexpr Value I32(int32_t value) {
        Value out;
        out.type = ParamType::I32;
        out.data.i32 = value;
        return out;
    }

    static constexpr Value U32(uint32_t value) {
        Value out;
        out.type = ParamType::U32;
        out.data.u32 = value;
        return out;
    }

    static constexpr Value Bool(bool value) {
        Value out;
        out.type = ParamType::Bool;
        out.data.boolean = value ? 1u : 0u;
        return out;
    }
};

inline double ToDouble(const Value& value) {
    switch (value.type) {
        case ParamType::F32:
            return value.data.f32;
        case ParamType::I32:
            return value.data.i32;
        case ParamType::U32:
            return value.data.u32;
        case ParamType::Bool:
            return value.data.boolean ? 1.0 : 0.0;
    }
    return 0.0;
}

inline bool IsFiniteValue(const Value& value) {
    return value.type != ParamType::F32 || std::isfinite(value.data.f32);
}

inline bool EqualValue(const Value& a, const Value& b) {
    if (a.type != b.type) {
        return false;
    }

    switch (a.type) {
        case ParamType::F32:
            return a.data.f32 == b.data.f32;
        case ParamType::I32:
            return a.data.i32 == b.data.i32;
        case ParamType::U32:
            return a.data.u32 == b.data.u32;
        case ParamType::Bool:
            return a.data.boolean == b.data.boolean;
    }
    return false;
}

inline void EncodeValue8(const Value& value, uint8_t out[8]) {
    std::memset(out, 0, 8);
    switch (value.type) {
        case ParamType::F32:
            std::memcpy(out, &value.data.f32, 4);
            break;
        case ParamType::I32:
            std::memcpy(out, &value.data.i32, 4);
            break;
        case ParamType::U32:
            std::memcpy(out, &value.data.u32, 4);
            break;
        case ParamType::Bool:
            out[0] = value.data.boolean ? 1u : 0u;
            break;
    }
}

inline bool DecodeValue8(ParamType type, const uint8_t in[8], Value* out) {
    if (out == nullptr) {
        return false;
    }

    out->type = type;
    switch (type) {
        case ParamType::F32:
            std::memcpy(&out->data.f32, in, 4);
            return std::isfinite(out->data.f32);
        case ParamType::I32:
            std::memcpy(&out->data.i32, in, 4);
            return true;
        case ParamType::U32:
            std::memcpy(&out->data.u32, in, 4);
            return true;
        case ParamType::Bool:
            out->data.boolean = in[0] ? 1u : 0u;
            return true;
    }
    return false;
}

}  // namespace tune
