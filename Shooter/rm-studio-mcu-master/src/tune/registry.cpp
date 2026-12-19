// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#include "tune/registry.hpp"

#include <cmath>
#include <cstring>

#include "tune/crc.hpp"

extern "C" {
extern const tune::ParamDescriptor __start_rm_tune_params[] __attribute__((weak));
extern const tune::ParamDescriptor __stop_rm_tune_params[] __attribute__((weak));
}

namespace tune {

Registry Registry::FromLinker() {
    return Registry(__start_rm_tune_params, __stop_rm_tune_params);
}

const ParamDescriptor* Registry::Find(uint32_t id) const {
    for (std::size_t i = 0; i < Count(); ++i) {
        if (begin_[i].id == id) {
            return &begin_[i];
        }
    }
    return nullptr;
}

int Registry::IndexOf(uint32_t id) const {
    for (std::size_t i = 0; i < Count(); ++i) {
        if (begin_[i].id == id) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

Value Registry::ReadPtr(const ParamDescriptor& param) const {
    switch (param.type) {
        case ParamType::F32:
            return Value::F32(*static_cast<float*>(param.value_ptr));
        case ParamType::I32:
            return Value::I32(*static_cast<int32_t*>(param.value_ptr));
        case ParamType::U32:
            return Value::U32(*static_cast<uint32_t*>(param.value_ptr));
        case ParamType::Bool:
            return Value::Bool(*static_cast<bool*>(param.value_ptr));
    }
    return {};
}

void Registry::WritePtr(const ParamDescriptor& param, const Value& value) const {
    switch (param.type) {
        case ParamType::F32:
            *static_cast<float*>(param.value_ptr) = value.data.f32;
            break;
        case ParamType::I32:
            *static_cast<int32_t*>(param.value_ptr) = value.data.i32;
            break;
        case ParamType::U32:
            *static_cast<uint32_t*>(param.value_ptr) = value.data.u32;
            break;
        case ParamType::Bool:
            *static_cast<bool*>(param.value_ptr) = value.data.boolean != 0;
            break;
    }
}

bool Registry::Read(uint32_t id, Value* out) const {
    const ParamDescriptor* param = Find(id);
    if (param == nullptr || out == nullptr || !(param->flags & kReadable)) {
        return false;
    }

    *out = ReadPtr(*param);
    return true;
}

bool Registry::ValidateValue(const ParamDescriptor& param, const Value& value,
                             const Value* current) const {
    if (value.type != param.type || !IsFiniteValue(value)) {
        return false;
    }

    const double numeric = ToDouble(value);
    if (numeric < param.min_value || numeric > param.max_value) {
        return false;
    }

    if (current != nullptr && param.max_step > 0.0f &&
        std::fabs(numeric - ToDouble(*current)) >
            static_cast<double>(param.max_step)) {
        return false;
    }

    return true;
}

bool Registry::WriteAt(std::size_t index, const Value& value,
                       bool invoke_apply) const {
    const ParamDescriptor* param = At(index);
    if (param == nullptr || !ValidateValue(*param, value, nullptr)) {
        return false;
    }

    WritePtr(*param, value);
    if (invoke_apply && param->apply != nullptr) {
        param->apply(param->id, param->apply_ctx);
    }
    return true;
}

bool Registry::Write(uint32_t id, const Value& value, bool invoke_apply) const {
    const int index = IndexOf(id);
    return index >= 0 &&
           WriteAt(static_cast<std::size_t>(index), value, invoke_apply);
}

bool Registry::SetFactoryAt(std::size_t index, bool invoke_apply) const {
    const ParamDescriptor* param = At(index);
    return param != nullptr && WriteAt(index, param->factory, invoke_apply);
}

void Registry::SetAllFactory(bool invoke_apply) const {
    for (std::size_t i = 0; i < Count(); ++i) {
        (void)SetFactoryAt(i, invoke_apply);
    }
}

uint16_t Registry::FactoryFingerprint(const ParamDescriptor& param) const {
    uint8_t bytes[4 + 1 + 8]{};
    std::memcpy(bytes, &param.id, 4);
    bytes[4] = static_cast<uint8_t>(param.type);
    EncodeValue8(param.factory, bytes + 5);
    return Crc16(bytes, sizeof(bytes));
}

uint16_t Registry::FactorySignature() const {
    // Informational whole-registry signature must not depend on linker/object
    // order. Per-parameter FactoryFingerprint is the authoritative migration
    // key.
    uint16_t signature = 0xFFFFu;
    for (std::size_t i = 0; i < Count(); ++i) {
        signature ^= FactoryFingerprint(begin_[i]);
    }
    return signature;
}

}  // namespace tune
