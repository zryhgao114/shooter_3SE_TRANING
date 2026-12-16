// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#include "tune/config_store.hpp"

#include <cstring>

#include "tune/crc.hpp"

namespace tune {

void ConfigStore::CaptureCommitted() {
    for (std::size_t i = 0; i < registry_.Count() && i < kMaxParams; ++i) {
        registry_.Read(registry_.At(i)->id, &committed_[i]);
    }
}

void ConfigStore::CaptureExpected() {
    for (std::size_t i = 0; i < registry_.Count() && i < kMaxParams; ++i) {
        registry_.Read(registry_.At(i)->id, &expected_[i]);
    }
}

void ConfigStore::RestoreCommitted() {
    for (std::size_t i = 0; i < registry_.Count() && i < kMaxParams; ++i) {
        registry_.WriteAt(i, committed_[i], true);
    }
    CaptureExpected();
    dirty_ = false;
}

bool ConfigStore::ReadCommitted(uint32_t id, Value* out) const {
    const int i = registry_.IndexOf(id);
    if (i < 0 || out == nullptr) {
        return false;
    }
    *out = committed_[static_cast<std::size_t>(i)];
    return true;
}

void ConfigStore::GuardBoundValues() {
    for (std::size_t i = 0; i < registry_.Count() && i < kMaxParams; ++i) {
        Value current{};
        const auto* p = registry_.At(i);
        if (p == nullptr || !registry_.Read(p->id, &current)) {
            continue;
        }
        if (!EqualValue(current, expected_[i])) {
            registry_.WriteAt(i, expected_[i], true);
            ++guard_violations_;
        }
    }
}

bool ConfigStore::LoadSlot(uint8_t slot,
                           std::array<uint8_t, kMaxSnapshot>& buf,
                           StoreHeader* header) const {
    if (header == nullptr || storage_.read == nullptr ||
        storage_.slot_size < sizeof(StoreHeader)) {
        return false;
    }

    StoreHeader h{};
    if (!storage_.read(storage_.ctx, slot, 0, &h, sizeof(h))) {
        return false;
    }
    if (h.magic != kStoreMagic || h.format_version != kStoreFormatVersion ||
        h.payload_size < sizeof(StoreHeader) || h.payload_size > kMaxSnapshot ||
        h.payload_size > storage_.slot_size) {
        return false;
    }
    if (!storage_.read(storage_.ctx, slot, 0, buf.data(), h.payload_size)) {
        return false;
    }

    auto* in = reinterpret_cast<StoreHeader*>(buf.data());
    const uint16_t expected = in->crc16;
    in->crc16 = 0;
    const uint16_t actual = Crc16(buf.data(), h.payload_size);
    in->crc16 = expected;
    if (actual != expected) {
        return false;
    }

    *header = *in;
    return true;
}

bool ConfigStore::ApplySnapshot(const std::array<uint8_t, kMaxSnapshot>& buf,
                                const StoreHeader& h,
                                bool* defaults_changed) {
    if (defaults_changed != nullptr) {
        *defaults_changed = false;
    }
    if (h.param_count > kMaxParams) {
        return false;
    }

    const std::size_t need =
        sizeof(StoreHeader) + static_cast<std::size_t>(h.param_count) * sizeof(StoreRecord);
    if (need > h.payload_size) {
        return false;
    }

    const auto* rec =
        reinterpret_cast<const StoreRecord*>(buf.data() + sizeof(StoreHeader));
    for (uint16_t i = 0; i < h.param_count; ++i) {
        const auto* p = registry_.Find(rec[i].id);
        if (p == nullptr || !(p->flags & kPersistent) ||
            p->type != static_cast<ParamType>(rec[i].type)) {
            continue;
        }
        if (rec[i].factory_fingerprint != registry_.FactoryFingerprint(*p)) {
            if (defaults_changed != nullptr) {
                *defaults_changed = true;
            }
            continue;
        }

        Value v{};
        if (!DecodeValue8(p->type, rec[i].value, &v) ||
            !registry_.ValidateValue(*p, v, nullptr)) {
            continue;
        }
        registry_.Write(p->id, v, false);
    }
    return true;
}

bool ConfigStore::BuildSnapshot(uint32_t generation,
                                std::array<uint8_t, kMaxSnapshot>& out,
                                std::size_t* len) const {
    if (len == nullptr || registry_.Count() > kMaxParams) {
        return false;
    }

    std::memset(out.data(), 0, out.size());
    auto* h = reinterpret_cast<StoreHeader*>(out.data());
    auto* rec = reinterpret_cast<StoreRecord*>(out.data() + sizeof(StoreHeader));
    uint16_t count = 0;

    for (std::size_t i = 0; i < registry_.Count(); ++i) {
        const auto* p = registry_.At(i);
        if (p == nullptr || !(p->flags & kPersistent)) {
            continue;
        }

        const std::size_t next_size =
            sizeof(StoreHeader) +
            (static_cast<std::size_t>(count) + 1u) * sizeof(StoreRecord);
        if (next_size > out.size()) {
            return false;
        }

        Value v{};
        if (!registry_.Read(p->id, &v)) {
            continue;
        }

        rec[count].id = p->id;
        rec[count].type = static_cast<uint8_t>(p->type);
        rec[count].size = 8;
        rec[count].factory_fingerprint = registry_.FactoryFingerprint(*p);
        EncodeValue8(v, rec[count].value);
        ++count;
    }

    const std::size_t total =
        sizeof(StoreHeader) + static_cast<std::size_t>(count) * sizeof(StoreRecord);
    h->magic = kStoreMagic;
    h->format_version = kStoreFormatVersion;
    h->schema_version = kSchemaVersion;
    h->generation = generation;
    h->param_count = count;
    h->payload_size = static_cast<uint16_t>(total);
    h->crc16 = 0;
    h->reserved = 0;
    h->crc16 = Crc16(out.data(), total);
    *len = total;
    return true;
}

BootResult ConfigStore::Init() {
    if (registry_.Count() > kMaxParams) {
        return BootResult::StorageError;
    }

    registry_.SetAllFactory(false);
    CaptureCommitted();
    CaptureExpected();

    StoreHeader h0{};
    StoreHeader h1{};
    const bool v0 = LoadSlot(0, scratch_, &h0);
    const bool v1 = LoadSlot(1, verify_, &h1);
    if (!v0 && !v1) {
        if (!SaveSession()) {
            return BootResult::StorageError;
        }
        return BootResult::InitializedFactory;
    }

    const bool use1 = v1 && (!v0 || Newer(h1.generation, h0.generation));
    const auto& h = use1 ? h1 : h0;
    const auto& b = use1 ? verify_ : scratch_;
    active_slot_ = use1 ? 1 : 0;
    generation_ = h.generation;

    if (h.schema_version != kSchemaVersion) {
        registry_.SetAllFactory(false);
        CaptureExpected();
        dirty_ = true;
        if (!SaveSession()) {
            return BootResult::StorageError;
        }
        return BootResult::SchemaReset;
    }

    bool defaults_changed = false;
    if (!ApplySnapshot(b, h, &defaults_changed)) {
        registry_.SetAllFactory(false);
        defaults_changed = true;
    }
    CaptureCommitted();
    CaptureExpected();
    dirty_ = false;

    if (defaults_changed) {
        dirty_ = true;
        if (!SaveSession()) {
            return BootResult::StorageError;
        }
        return BootResult::FactoryDefaultsUpdated;
    }
    return BootResult::Loaded;
}

bool ConfigStore::WriteSession(uint32_t id, const Value& v, bool invoke) {
    const int i = registry_.IndexOf(id);
    if (i < 0) {
        return false;
    }
    if (!registry_.WriteAt(static_cast<std::size_t>(i), v, invoke)) {
        return false;
    }
    registry_.Read(id, &expected_[static_cast<std::size_t>(i)]);
    dirty_ = true;
    return true;
}

bool ConfigStore::SaveSession() {
    if (validator_ != nullptr && !validator_(validator_ctx_)) {
        return false;
    }
    if (storage_.erase == nullptr || storage_.write == nullptr || storage_.read == nullptr) {
        return false;
    }

    const uint32_t next = generation_ + 1;
    std::size_t len = 0;
    if (!BuildSnapshot(next, scratch_, &len)) {
        return false;
    }

    const uint8_t target = active_slot_ == 0 ? 1 : 0;
    if (!storage_.erase(storage_.ctx, target) ||
        !storage_.write(storage_.ctx, target, 0, scratch_.data(), len)) {
        return false;
    }

    StoreHeader verify_header{};
    if (!LoadSlot(target, verify_, &verify_header) || verify_header.generation != next) {
        return false;
    }

    active_slot_ = target;
    generation_ = next;
    CaptureCommitted();
    CaptureExpected();
    dirty_ = false;
    return true;
}

void ConfigStore::DiscardSession() {
    RestoreCommitted();
}

bool ConfigStore::ResetFactoryAndSave() {
    registry_.SetAllFactory(true);
    CaptureExpected();
    dirty_ = true;
    return SaveSession();
}

}  // namespace tune
