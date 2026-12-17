// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#pragma once

#include <cstddef>
#include <cstdint>

#include "tune/param.hpp"

namespace tune {

class Registry {
 public:
    Registry(const ParamDescriptor* begin, const ParamDescriptor* end)
        : begin_(begin), end_(end) {}

    static Registry FromLinker();

    std::size_t Count() const {
        return begin_ != nullptr && end_ != nullptr && end_ >= begin_
                   ? static_cast<std::size_t>(end_ - begin_)
                   : 0u;
    }

    const ParamDescriptor* At(std::size_t index) const {
        return index < Count() ? begin_ + index : nullptr;
    }

    const ParamDescriptor* Find(uint32_t id) const;
    int IndexOf(uint32_t id) const;
    bool Read(uint32_t id, Value* out) const;
    bool Write(uint32_t id, const Value& value, bool invoke_apply = true) const;
    bool WriteAt(std::size_t index, const Value& value,
                 bool invoke_apply = true) const;
    bool SetFactoryAt(std::size_t index, bool invoke_apply = false) const;
    void SetAllFactory(bool invoke_apply = false) const;
    uint16_t FactoryFingerprint(const ParamDescriptor& param) const;
    uint16_t FactorySignature() const;
    bool ValidateValue(const ParamDescriptor& param, const Value& value,
                       const Value* current = nullptr) const;

 private:
    Value ReadPtr(const ParamDescriptor& param) const;
    void WritePtr(const ParamDescriptor& param, const Value& value) const;

    const ParamDescriptor* begin_{nullptr};
    const ParamDescriptor* end_{nullptr};
};

}  // namespace tune
