/*
 * RM Studio MCU integration facade for the STM32 firmware.
 *
 * Design notes
 * ------------
 * The RM Studio MCU library normally discovers parameters and watches through
 * linker sections (TUNE_BIND_* / RM_WATCH_* macros). Those macros require the
 * address of the bound variable at compile time. This project needs runtime
 * registrations (the application hands over pointers to its own gains and
 * telemetry variables), so this facade keeps small RAM descriptor tables and
 * passes them directly to tune::Registry / rm_studio::WatchRegistry instead of
 * calling the linker-based FromLinker() helpers. Both constructors are public
 * API of the library, so no library modification is required.
 *
 * Everything in this file runs in one low-priority task except
 * RM_Studio_PushRx(), which is the single-producer ISR/DMA callback.
 */

#include "RM_Studio.h"

#include <cstddef>
#include <cstring>
#include <new>

#include "rm_studio/io.hpp"
#include "rm_studio/monitor_service.hpp"
#include "rm_studio/studio_runtime.hpp"
#include "rm_studio/trace.hpp"
#include "rm_studio/watch.hpp"
#include "tune/config_store.hpp"
#include "tune/param.hpp"
#include "tune/registry.hpp"
#include "tune/service.hpp"
#include "tune/storage.hpp"
#include "tune/value.hpp"

#if RM_STUDIO_USE_HAL_DEFAULT
extern "C" {
#include "main.h"
#include "usart.h"
}
#endif

namespace {

/* ------------------------------------------------------------------ */
/* compile-time checks                                                 */
/* ------------------------------------------------------------------ */

constexpr std::size_t kMaxParams = RM_STUDIO_MAX_REGISTERED_PARAMS;
constexpr std::size_t kMaxWatches = RM_STUDIO_MAX_REGISTERED_WATCHES;

static_assert(kMaxParams > 0u && kMaxParams <= tune::kMaxParams,
              "RM_STUDIO_MAX_REGISTERED_PARAMS out of range");
/* Registered watches may exceed the library's simultaneous-subscription limit
 * (RM_STUDIO_MAX_WATCH). Only the active-subscription table is limited. */
static_assert(kMaxWatches > 0u,
              "RM_STUDIO_MAX_REGISTERED_WATCHES out of range");
static_assert((RM_STUDIO_RX_RING_SIZE > 1u) &&
                  ((RM_STUDIO_RX_RING_SIZE & (RM_STUDIO_RX_RING_SIZE - 1u)) == 0u),
              "RM_STUDIO_RX_RING_SIZE must be a power of two");

static_assert(static_cast<int>(tune::WritePolicy::Live) ==
                  static_cast<int>(RM_STUDIO_WRITE_LIVE),
              "write policy ABI");
static_assert(static_cast<int>(tune::WritePolicy::SafeOnly) ==
                  static_cast<int>(RM_STUDIO_WRITE_SAFE_ONLY),
              "write policy ABI");
static_assert(static_cast<int>(tune::WritePolicy::KillOnly) ==
                  static_cast<int>(RM_STUDIO_WRITE_KILL_ONLY),
              "write policy ABI");
static_assert(static_cast<int>(tune::WritePolicy::ReadOnly) ==
                  static_cast<int>(RM_STUDIO_WRITE_READ_ONLY),
              "write policy ABI");
static_assert(static_cast<int>(tune::BootResult::Loaded) ==
                  static_cast<int>(RM_STUDIO_BOOT_LOADED),
              "boot result ABI");
static_assert(static_cast<int>(tune::BootResult::StorageError) ==
                  static_cast<int>(RM_STUDIO_BOOT_STORAGE_ERROR),
              "boot result ABI");
static_assert(static_cast<int>(rm_studio::WatchType::F32) ==
                  static_cast<int>(RM_STUDIO_WATCH_F32),
              "watch type ABI");
static_assert(static_cast<int>(rm_studio::WatchType::I32) ==
                  static_cast<int>(RM_STUDIO_WATCH_I32),
              "watch type ABI");
static_assert(static_cast<int>(rm_studio::WatchType::U32) ==
                  static_cast<int>(RM_STUDIO_WATCH_U32),
              "watch type ABI");
static_assert(static_cast<int>(rm_studio::WatchType::Bool) ==
                  static_cast<int>(RM_STUDIO_WATCH_BOOL),
              "watch type ABI");
static_assert(static_cast<int>(rm_studio::WatchType::I16) ==
                  static_cast<int>(RM_STUDIO_WATCH_I16),
              "watch type ABI");
static_assert(static_cast<int>(rm_studio::WatchType::U16) ==
                  static_cast<int>(RM_STUDIO_WATCH_U16),
              "watch type ABI");
static_assert(static_cast<int>(rm_studio::WatchType::I8) ==
                  static_cast<int>(RM_STUDIO_WATCH_I8),
              "watch type ABI");
static_assert(static_cast<int>(rm_studio::WatchType::U8) ==
                  static_cast<int>(RM_STUDIO_WATCH_U8),
              "watch type ABI");

/* ------------------------------------------------------------------ */
/* descriptor tables (RAM)                                             */
/* ------------------------------------------------------------------ */

constexpr std::size_t kParamComponentSize = 24;
constexpr std::size_t kParamNameSize = 40;
constexpr std::size_t kParamUnitSize = 12;
constexpr std::size_t kWatchGroupSize = 24;
constexpr std::size_t kWatchNameSize = 40;
constexpr std::size_t kWatchUnitSize = 12;

tune::ParamDescriptor g_param_descs[kMaxParams]{};
char g_param_component[kMaxParams][kParamComponentSize]{};
char g_param_name[kMaxParams][kParamNameSize]{};
char g_param_unit[kMaxParams][kParamUnitSize]{};
std::size_t g_param_count = 0u;

rm_studio::WatchDescriptor g_watch_descs[kMaxWatches]{};
char g_watch_group[kMaxWatches][kWatchGroupSize]{};
char g_watch_name[kMaxWatches][kWatchNameSize]{};
char g_watch_unit[kMaxWatches][kWatchUnitSize]{};
std::size_t g_watch_count = 0u;

bool g_initialized = false;

/* ------------------------------------------------------------------ */
/* hardware hooks                                                      */
/* ------------------------------------------------------------------ */

RM_StudioUartWriteFn g_uart_write = nullptr;
RM_StudioNowMsFn g_now_ms = nullptr;
RM_StudioNowUsFn g_now_us = nullptr;
RM_StudioVehicleStateFn g_vehicle_state = nullptr;
RM_StudioStorageReadFn g_storage_read = nullptr;
RM_StudioStorageEraseFn g_storage_erase = nullptr;
RM_StudioStorageWriteFn g_storage_write = nullptr;
uint32_t g_storage_slot_size = 0u;

/* ------------------------------------------------------------------ */
/* software RX ring (ISR -> low-priority task)                         */
/* ------------------------------------------------------------------ */

constexpr uint16_t kRingMask =
    static_cast<uint16_t>(RM_STUDIO_RX_RING_SIZE - 1u);

volatile uint8_t g_rx_ring[RM_STUDIO_RX_RING_SIZE]{};
volatile uint16_t g_rx_head = 0u;
volatile uint16_t g_rx_tail = 0u;
volatile uint32_t g_rx_dropped = 0u;

/* ------------------------------------------------------------------ */
/* static storage for the non-default-constructible library objects    */
/* ------------------------------------------------------------------ */

alignas(tune::ConfigStore) unsigned char g_config_store_mem[sizeof(tune::ConfigStore)]{};
alignas(tune::Service) unsigned char g_tune_service_mem[sizeof(tune::Service)]{};
alignas(rm_studio::MonitorService)
    unsigned char g_monitor_service_mem[sizeof(rm_studio::MonitorService)]{};
alignas(rm_studio::StudioRuntime)
    unsigned char g_studio_runtime_mem[sizeof(rm_studio::StudioRuntime)]{};

tune::ConfigStore* g_config_store = nullptr;
tune::Service* g_tune_service = nullptr;
rm_studio::MonitorService* g_monitor_service = nullptr;
rm_studio::StudioRuntime* g_studio_runtime = nullptr;

RM_StudioBootResult g_boot_result = RM_STUDIO_BOOT_NOT_RUN;

/* ------------------------------------------------------------------ */
/* small helpers                                                       */
/* ------------------------------------------------------------------ */

void CopyText(char* dst, std::size_t capacity, const char* src) {
    if (capacity == 0u) {
        return;
    }
    if (src == nullptr) {
        src = "";
    }
    const std::size_t src_len = std::strlen(src);
    const std::size_t copy_len =
        src_len < (capacity - 1u) ? src_len : (capacity - 1u);
    std::memcpy(dst, src, copy_len);
    dst[copy_len] = '\0';
}

bool ConvertPolicy(RM_StudioWritePolicy in, tune::WritePolicy* out) {
    if (out == nullptr) {
        return false;
    }
    switch (in) {
        case RM_STUDIO_WRITE_LIVE:
            *out = tune::WritePolicy::Live;
            return true;
        case RM_STUDIO_WRITE_SAFE_ONLY:
            *out = tune::WritePolicy::SafeOnly;
            return true;
        case RM_STUDIO_WRITE_KILL_ONLY:
            *out = tune::WritePolicy::KillOnly;
            return true;
        case RM_STUDIO_WRITE_READ_ONLY:
            *out = tune::WritePolicy::ReadOnly;
            return true;
        default:
            return false;
    }
}

bool ConvertWatchType(RM_StudioWatchType in, rm_studio::WatchType* out) {
    if (out == nullptr) {
        return false;
    }
    switch (in) {
        case RM_STUDIO_WATCH_F32:
            *out = rm_studio::WatchType::F32;
            return true;
        case RM_STUDIO_WATCH_I32:
            *out = rm_studio::WatchType::I32;
            return true;
        case RM_STUDIO_WATCH_U32:
            *out = rm_studio::WatchType::U32;
            return true;
        case RM_STUDIO_WATCH_BOOL:
            *out = rm_studio::WatchType::Bool;
            return true;
        case RM_STUDIO_WATCH_I16:
            *out = rm_studio::WatchType::I16;
            return true;
        case RM_STUDIO_WATCH_U16:
            *out = rm_studio::WatchType::U16;
            return true;
        case RM_STUDIO_WATCH_I8:
            *out = rm_studio::WatchType::I8;
            return true;
        case RM_STUDIO_WATCH_U8:
            *out = rm_studio::WatchType::U8;
            return true;
        default:
            return false;
    }
}

/* Registers one PID triple with the ranges used by the original sketch:
 * kp 0..50 step 0.1, ki/kd 0..10 step 0.01, no max_step. */
bool RegisterPidThree(const char* component, const char* kp_name,
                      const char* ki_name, const char* kd_name, float* kp,
                      float* ki, float* kd, RM_StudioWritePolicy policy) {
    if (kp == nullptr || ki == nullptr || kd == nullptr) {
        return false;
    }
    return RM_StudioRegisterParamF32(component, kp_name, kp, 0.0f, 500.0f,
                                     0.1f, 0.0f, policy) &&
           RM_StudioRegisterParamF32(component, ki_name, ki, 0.0f, 10.0f,
                                     0.01f, 0.0f, policy) &&
           RM_StudioRegisterParamF32(component, kd_name, kd, 0.0f, 10.0f,
                                     0.01f, 0.0f, policy);
}

const char* const kShooterParamNames[3][3] = {
    {"Fric1.kp", "Fric1.ki", "Fric1.kd"},
    {"Fric2.kp", "Fric2.ki", "Fric2.kd"},
    {"Fric3.kp", "Fric3.ki", "Fric3.kd"},
};

bool PrepareParam(const char* component, const char* name, std::size_t* index) {
    if (g_initialized || index == nullptr || g_param_count >= kMaxParams) {
        return false;
    }

    const std::size_t slot = g_param_count;
    CopyText(g_param_component[slot], sizeof(g_param_component[slot]), component);
    CopyText(g_param_name[slot], sizeof(g_param_name[slot]), name);
    g_param_unit[slot][0] = '\0';

    const uint32_t id =
        tune::StableId(g_param_component[slot], g_param_name[slot]);
    for (std::size_t i = 0u; i < g_param_count; ++i) {
        if (g_param_descs[i].id == id) {
            return false;
        }
    }

    *index = slot;
    return true;
}

bool PrepareWatch(const char* group, const char* name, const char* unit,
                  std::size_t* index) {
    if (g_initialized || index == nullptr || g_watch_count >= kMaxWatches) {
        return false;
    }

    const std::size_t slot = g_watch_count;
    CopyText(g_watch_group[slot], sizeof(g_watch_group[slot]), group);
    CopyText(g_watch_name[slot], sizeof(g_watch_name[slot]), name);
    CopyText(g_watch_unit[slot], sizeof(g_watch_unit[slot]), unit);

    const uint32_t id = rm_studio::StableWatchId(g_watch_group[slot],
                                                 g_watch_name[slot]);
    for (std::size_t i = 0u; i < g_watch_count; ++i) {
        if (g_watch_descs[i].id == id) {
            return false;
        }
    }

    *index = slot;
    return true;
}

/* ------------------------------------------------------------------ */
/* default HAL adaptation                                              */
/* ------------------------------------------------------------------ */

uint32_t DefaultNowMs() {
#if RM_STUDIO_USE_HAL_DEFAULT
    return HAL_GetTick();
#else
    return 0u;
#endif
}

bool DefaultUartWrite(const uint8_t* data, uint16_t len) {
#if RM_STUDIO_USE_HAL_DEFAULT
    if (data == nullptr || len == 0u) {
        return false;
    }
    return HAL_UART_Transmit(&RM_STUDIO_UART_HANDLE,
                             const_cast<uint8_t*>(data), len,
                             RM_STUDIO_UART_TX_TIMEOUT_MS) == HAL_OK;
#else
    (void)data;
    (void)len;
    return false;
#endif
}

/* ------------------------------------------------------------------ */
/* RAM storage fallback (not persistent across reset)                  */
/* ------------------------------------------------------------------ */

#if RM_STUDIO_RAM_STORAGE_FALLBACK
uint8_t g_ram_slots[2][RM_STUDIO_RAM_SLOT_BYTES]{};

bool RamRead(void*, uint8_t slot, std::size_t offset, void* dst,
             std::size_t len) {
    if (slot > 1u || dst == nullptr || offset > RM_STUDIO_RAM_SLOT_BYTES ||
        len > RM_STUDIO_RAM_SLOT_BYTES - offset) {
        return false;
    }
    std::memcpy(dst, g_ram_slots[slot] + offset, len);
    return true;
}

bool RamErase(void*, uint8_t slot) {
    if (slot > 1u) {
        return false;
    }
    std::memset(g_ram_slots[slot], 0xFF, sizeof(g_ram_slots[slot]));
    return true;
}

bool RamWrite(void*, uint8_t slot, std::size_t offset, const void* src,
              std::size_t len) {
    if (slot > 1u || src == nullptr || offset > RM_STUDIO_RAM_SLOT_BYTES ||
        len > RM_STUDIO_RAM_SLOT_BYTES - offset) {
        return false;
    }
    std::memcpy(g_ram_slots[slot] + offset, src, len);
    return true;
}
#endif

/* ------------------------------------------------------------------ */
/* library callback adapters                                           */
/* ------------------------------------------------------------------ */

uint32_t NowMsAdapter(void*) {
    return g_now_ms != nullptr ? g_now_ms() : DefaultNowMs();
}

uint32_t NowUsAdapter(void*) {
    if (g_now_us != nullptr) {
        return g_now_us();
    }
    return NowMsAdapter(nullptr) * 1000u;
}

tune::VehicleState VehicleStateAdapter(void*) {
    if (g_vehicle_state == nullptr) {
        /* Default to KILL so bring-up works before the real safety state is
         * wired in. Register RM_StudioRegisterVehicleState() for the real
         * vehicle state machine. */
        return tune::VehicleState::Kill;
    }

    switch (g_vehicle_state()) {
        case RM_STUDIO_VEHICLE_KILL:
            return tune::VehicleState::Kill;
        case RM_STUDIO_VEHICLE_SAFE:
            return tune::VehicleState::Safe;
        case RM_STUDIO_VEHICLE_ARMED:
            return tune::VehicleState::Armed;
        case RM_STUDIO_VEHICLE_RUNNING:
            return tune::VehicleState::Running;
        case RM_STUDIO_VEHICLE_FAULT:
            return tune::VehicleState::Fault;
        default:
            /* Unknown is treated as FAULT so writes are denied. */
            return tune::VehicleState::Fault;
    }
}

bool UserStorageRead(void*, uint8_t slot, std::size_t offset, void* dst,
                     std::size_t len) {
    return g_storage_read != nullptr &&
           g_storage_read(slot, static_cast<uint32_t>(offset), dst,
                          static_cast<uint32_t>(len));
}

bool UserStorageErase(void*, uint8_t slot) {
    return g_storage_erase != nullptr && g_storage_erase(slot);
}

bool UserStorageWrite(void*, uint8_t slot, std::size_t offset, const void* src,
                      std::size_t len) {
    return g_storage_write != nullptr &&
           g_storage_write(slot, static_cast<uint32_t>(offset), src,
                           static_cast<uint32_t>(len));
}

int32_t TransportTryRead(void*, uint8_t* dst, std::size_t capacity) {
    if (dst == nullptr || capacity == 0u) {
        return 0;
    }

    uint16_t tail = g_rx_tail;
    const uint16_t head = g_rx_head;
    std::size_t count = 0u;
    while (tail != head && count < capacity) {
        dst[count++] = g_rx_ring[tail];
        tail = static_cast<uint16_t>((tail + 1u) & kRingMask);
    }
    g_rx_tail = tail;
    return static_cast<int32_t>(count);
}

int32_t TransportTryWrite(void*, const uint8_t* src, std::size_t len) {
    if (src == nullptr || len == 0u || len > 0xFFFFu) {
        return 0;
    }

    RM_StudioUartWriteFn write =
        g_uart_write != nullptr ? g_uart_write : &DefaultUartWrite;
    if (!write(src, static_cast<uint16_t>(len))) {
        return 0;
    }
    return static_cast<int32_t>(len);
}

tune::StorageBackend BuildStorageBackend() {
    tune::StorageBackend backend{};

    if (g_storage_read != nullptr && g_storage_erase != nullptr &&
        g_storage_write != nullptr) {
        backend.ctx = nullptr;
        backend.slot_size = g_storage_slot_size;
        backend.read = &UserStorageRead;
        backend.erase = &UserStorageErase;
        backend.write = &UserStorageWrite;
        return backend;
    }

#if RM_STUDIO_RAM_STORAGE_FALLBACK
    backend.ctx = nullptr;
    backend.slot_size = RM_STUDIO_RAM_SLOT_BYTES;
    backend.read = &RamRead;
    backend.erase = &RamErase;
    backend.write = &RamWrite;
#endif

    return backend;
}

}  // namespace

/* ------------------------------------------------------------------ */
/* public C API                                                        */
/* ------------------------------------------------------------------ */

extern "C" {

/* ---------------- parameter registration ---------------- */

bool RM_StudioRegisterParamF32(const char* component, const char* name,
                               float* value, float min_value, float max_value,
                               float step, float max_step,
                               RM_StudioWritePolicy policy_in) {
    if (value == nullptr) {
        return false;
    }
    tune::WritePolicy policy;
    if (!ConvertPolicy(policy_in, &policy)) {
        return false;
    }

    std::size_t index = 0u;
    if (!PrepareParam(component, name, &index)) {
        return false;
    }

    g_param_descs[index] = tune::F32(
        tune::StableId(g_param_component[index], g_param_name[index]),
        g_param_component[index], g_param_name[index],
        g_param_unit[index], value, *value, min_value, max_value, step,
        policy, max_step);
    g_param_count = index + 1u;
    return true;
}

bool RM_StudioRegisterParamI32(const char* component, const char* name,
                               int32_t* value, float min_value,
                               float max_value, float step, float max_step,
                               RM_StudioWritePolicy policy_in) {
    if (value == nullptr) {
        return false;
    }
    tune::WritePolicy policy;
    if (!ConvertPolicy(policy_in, &policy)) {
        return false;
    }

    std::size_t index = 0u;
    if (!PrepareParam(component, name, &index)) {
        return false;
    }

    g_param_descs[index] = tune::I32(
        tune::StableId(g_param_component[index], g_param_name[index]),
        g_param_component[index], g_param_name[index],
        g_param_unit[index], value, *value, min_value, max_value, step,
        policy, max_step);
    g_param_count = index + 1u;
    return true;
}

bool RM_StudioRegisterParamU32(const char* component, const char* name,
                               uint32_t* value, float min_value,
                               float max_value, float step, float max_step,
                               RM_StudioWritePolicy policy_in) {
    if (value == nullptr) {
        return false;
    }
    tune::WritePolicy policy;
    if (!ConvertPolicy(policy_in, &policy)) {
        return false;
    }

    std::size_t index = 0u;
    if (!PrepareParam(component, name, &index)) {
        return false;
    }

    g_param_descs[index] = tune::U32(
        tune::StableId(g_param_component[index], g_param_name[index]),
        g_param_component[index], g_param_name[index],
        g_param_unit[index], value, *value, min_value, max_value, step,
        policy, max_step);
    g_param_count = index + 1u;
    return true;
}

bool RM_StudioRegisterParamBool(const char* component, const char* name,
                                bool* value, RM_StudioWritePolicy policy_in) {
    if (value == nullptr) {
        return false;
    }
    tune::WritePolicy policy;
    if (!ConvertPolicy(policy_in, &policy)) {
        return false;
    }

    std::size_t index = 0u;
    if (!PrepareParam(component, name, &index)) {
        return false;
    }

    g_param_descs[index] = tune::Bool(
        tune::StableId(g_param_component[index], g_param_name[index]),
        g_param_component[index], g_param_name[index], value, *value, policy);
    g_param_count = index + 1u;
    return true;
}

bool RM_StudioRegisterYawParams(float* kp, float* ki, float* kd,
                                RM_StudioWritePolicy policy) {
    if (kp == nullptr || ki == nullptr || kd == nullptr) {
        return false;
    }
    return RM_StudioRegisterParamF32("Gimbal", "Yaw.kp", kp, 0.0f, 500.0f,
                                     0.1f, 0.0f, policy) &&
           RM_StudioRegisterParamF32("Gimbal", "Yaw.ki", ki, 0.0f, 10.0f,
                                     0.01f, 0.0f, policy) &&
           RM_StudioRegisterParamF32("Gimbal", "Yaw.kd", kd, 0.0f, 10.0f,
                                     0.01f, 0.0f, policy);
}

bool RM_StudioRegisterPitchParams(float* kp, float* ki, float* kd,
                                  RM_StudioWritePolicy policy) {
    if (kp == nullptr || ki == nullptr || kd == nullptr) {
        return false;
    }
    return RM_StudioRegisterParamF32("Gimbal", "Pitch.kp", kp, 0.0f, 500.0f,
                                     0.1f, 0.0f, policy) &&
           RM_StudioRegisterParamF32("Gimbal", "Pitch.ki", ki, 0.0f, 10.0f,
                                     0.01f, 0.0f, policy) &&
           RM_StudioRegisterParamF32("Gimbal", "Pitch.kd", kd, 0.0f, 10.0f,
                                     0.01f, 0.0f, policy);
}

bool RM_StudioRegisterDialParams(float* kp, float* ki, float* kd,
                                 RM_StudioWritePolicy policy) {
    if (kp == nullptr || ki == nullptr || kd == nullptr) {
        return false;
    }
    return RM_StudioRegisterParamF32("Dial", "kp", kp, 0.0f, 500.0f, 0.1f,
                                     0.0f, policy) &&
           RM_StudioRegisterParamF32("Dial", "ki", ki, 0.0f, 10.0f, 0.01f,
                                     0.0f, policy) &&
           RM_StudioRegisterParamF32("Dial", "kd", kd, 0.0f, 10.0f, 0.01f,
                                     0.0f, policy);
}

bool RM_StudioRegisterShooterParams(float* kp, float* ki, float* kd,
                                    RM_StudioWritePolicy policy) {
    if (kp == nullptr || ki == nullptr || kd == nullptr) {
        return false;
    }
    return RM_StudioRegisterParamF32("Shooter", "kp", kp, 0.0f, 500.0f, 0.1f,
                                     0.0f, policy) &&
           RM_StudioRegisterParamF32("Shooter", "ki", ki, 0.0f, 10.0f, 0.01f,
                                     0.0f, policy) &&
           RM_StudioRegisterParamF32("Shooter", "kd", kd, 0.0f, 10.0f, 0.01f,
                                     0.0f, policy);
}

bool RM_StudioRegisterYawParams_Position(float* kp, float* ki, float* kd,
                                         RM_StudioWritePolicy policy) {
    return RegisterPidThree("Gimbal", "YawPos.kp", "YawPos.ki", "YawPos.kd",
                            kp, ki, kd, policy);
}

bool RM_StudioRegisterYawParams_Speed(float* kp, float* ki, float* kd,
                                      RM_StudioWritePolicy policy) {
    return RegisterPidThree("Gimbal", "YawSpd.kp", "YawSpd.ki", "YawSpd.kd",
                            kp, ki, kd, policy);
}

bool RM_StudioRegisterPitchParams_Position(float* kp, float* ki, float* kd,
                                           RM_StudioWritePolicy policy) {
    return RegisterPidThree("Gimbal", "PitchPos.kp", "PitchPos.ki",
                            "PitchPos.kd", kp, ki, kd, policy);
}

bool RM_StudioRegisterPitchParams_Speed(float* kp, float* ki, float* kd,
                                        RM_StudioWritePolicy policy) {
    return RegisterPidThree("Gimbal", "PitchSpd.kp", "PitchSpd.ki",
                            "PitchSpd.kd", kp, ki, kd, policy);
}

bool RM_StudioRegisterDialParams_Position(float* kp, float* ki, float* kd,
                                          RM_StudioWritePolicy policy) {
    return RegisterPidThree("Dial", "Pos.kp", "Pos.ki", "Pos.kd", kp, ki, kd,
                            policy);
}

bool RM_StudioRegisterDialParams_Speed(float* kp, float* ki, float* kd,
                                       RM_StudioWritePolicy policy) {
    return RegisterPidThree("Dial", "Spd.kp", "Spd.ki", "Spd.kd", kp, ki, kd,
                            policy);
}

bool RM_StudioRegisterShooterParamsAt(uint8_t motor_index, float* kp,
                                      float* ki, float* kd,
                                      RM_StudioWritePolicy policy) {
    if (motor_index < 1u || motor_index > 3u) {
        return false;
    }
    const char* const* names =
        kShooterParamNames[static_cast<std::size_t>(motor_index - 1u)];
    return RegisterPidThree("Shooter", names[0], names[1], names[2], kp, ki,
                            kd, policy);
}

/* ---------------- watch registration ---------------- */

bool RM_StudioRegisterWatch(const char* group, const char* name,
                            const volatile void* value, RM_StudioWatchType type_in,
                            const char* unit, uint16_t recommended_hz,
                            uint16_t max_hz) {
    if (value == nullptr || recommended_hz == 0u || max_hz == 0u) {
        return false;
    }
    rm_studio::WatchType type;
    if (!ConvertWatchType(type_in, &type)) {
        return false;
    }
    if (recommended_hz > max_hz) {
        recommended_hz = max_hz;
    }

    std::size_t index = 0u;
    if (!PrepareWatch(group, name, unit, &index)) {
        return false;
    }

    rm_studio::WatchDescriptor descriptor{};
    descriptor.id = rm_studio::StableWatchId(g_watch_group[index],
                                             g_watch_name[index]);
    descriptor.group = g_watch_group[index];
    descriptor.name = g_watch_name[index];
    descriptor.unit = g_watch_unit[index];
    descriptor.address = value;
    descriptor.type = type;
    descriptor.recommended_hz = recommended_hz;
    descriptor.max_hz = max_hz;

    g_watch_descs[index] = descriptor;
    g_watch_count = index + 1u;
    return true;
}

bool RM_StudioRegisterWatchF32(const char* group, const char* name,
                               const volatile float* value, const char* unit,
                               uint16_t recommended_hz, uint16_t max_hz) {
    return RM_StudioRegisterWatch(group, name, value, RM_STUDIO_WATCH_F32, unit,
                                  recommended_hz, max_hz);
}

bool RM_StudioRegisterWatchBool(const char* group, const char* name,
                                const volatile bool* value, const char* unit,
                                uint16_t recommended_hz, uint16_t max_hz) {
    return RM_StudioRegisterWatch(group, name, value, RM_STUDIO_WATCH_BOOL,
                                  unit, recommended_hz, max_hz);
}

bool RM_StudioRegisterWatchI8(const char* group, const char* name,
                              const volatile int8_t* value, const char* unit,
                              uint16_t recommended_hz, uint16_t max_hz) {
    return RM_StudioRegisterWatch(group, name, value, RM_STUDIO_WATCH_I8, unit,
                                  recommended_hz, max_hz);
}

bool RM_StudioRegisterWatchU8(const char* group, const char* name,
                              const volatile uint8_t* value, const char* unit,
                              uint16_t recommended_hz, uint16_t max_hz) {
    return RM_StudioRegisterWatch(group, name, value, RM_STUDIO_WATCH_U8, unit,
                                  recommended_hz, max_hz);
}

bool RM_StudioRegisterWatchI16(const char* group, const char* name,
                               const volatile int16_t* value, const char* unit,
                               uint16_t recommended_hz, uint16_t max_hz) {
    return RM_StudioRegisterWatch(group, name, value, RM_STUDIO_WATCH_I16, unit,
                                  recommended_hz, max_hz);
}

bool RM_StudioRegisterWatchU16(const char* group, const char* name,
                               const volatile uint16_t* value,
                               const char* unit, uint16_t recommended_hz,
                               uint16_t max_hz) {
    return RM_StudioRegisterWatch(group, name, value, RM_STUDIO_WATCH_U16, unit,
                                  recommended_hz, max_hz);
}

bool RM_StudioRegisterWatchI32(const char* group, const char* name,
                               const volatile int32_t* value, const char* unit,
                               uint16_t recommended_hz, uint16_t max_hz) {
    return RM_StudioRegisterWatch(group, name, value, RM_STUDIO_WATCH_I32, unit,
                                  recommended_hz, max_hz);
}

bool RM_StudioRegisterWatchU32(const char* group, const char* name,
                               const volatile uint32_t* value,
                               const char* unit, uint16_t recommended_hz,
                               uint16_t max_hz) {
    return RM_StudioRegisterWatch(group, name, value, RM_STUDIO_WATCH_U32, unit,
                                  recommended_hz, max_hz);
}

bool RM_StudioRegister_Yaw(const volatile float* target,
                           const volatile float* angle,
                           const volatile float* error) {
    if (target == nullptr || angle == nullptr || error == nullptr) {
        return false;
    }
    return RM_StudioRegisterWatchF32(
               "Gimbal", "Yaw.Target", target, "", RM_STUDIO_WATCH_REC_HZ,
               RM_STUDIO_WATCH_MAX_HZ) &&
           RM_StudioRegisterWatchF32(
               "Gimbal", "Yaw.Angle", angle, "", RM_STUDIO_WATCH_REC_HZ,
               RM_STUDIO_WATCH_MAX_HZ) &&
           RM_StudioRegisterWatchF32(
               "Gimbal", "Yaw.Error", error, "", RM_STUDIO_WATCH_REC_HZ,
               RM_STUDIO_WATCH_MAX_HZ);
}

bool RM_StudioRegister_Pitch(const volatile float* target,
                             const volatile float* angle,
                             const volatile float* error) {
    if (target == nullptr || angle == nullptr || error == nullptr) {
        return false;
    }
    return RM_StudioRegisterWatchF32(
               "Gimbal", "Pitch.Target", target, "", RM_STUDIO_WATCH_REC_HZ,
               RM_STUDIO_WATCH_MAX_HZ) &&
           RM_StudioRegisterWatchF32(
               "Gimbal", "Pitch.Angle", angle, "", RM_STUDIO_WATCH_REC_HZ,
               RM_STUDIO_WATCH_MAX_HZ) &&
           RM_StudioRegisterWatchF32(
               "Gimbal", "Pitch.Error", error, "", RM_STUDIO_WATCH_REC_HZ,
               RM_STUDIO_WATCH_MAX_HZ);
}

bool RM_StudioRegister_Dial(const volatile float* target,
                            const volatile float* angle,
                            const volatile float* error) {
    if (target == nullptr || angle == nullptr || error == nullptr) {
        return false;
    }
    return RM_StudioRegisterWatchF32(
               "Dial", "Target", target, "", RM_STUDIO_WATCH_REC_HZ,
               RM_STUDIO_WATCH_MAX_HZ) &&
           RM_StudioRegisterWatchF32(
               "Dial", "Angle", angle, "", RM_STUDIO_WATCH_REC_HZ,
               RM_STUDIO_WATCH_MAX_HZ) &&
           RM_StudioRegisterWatchF32(
               "Dial", "Error", error, "", RM_STUDIO_WATCH_REC_HZ,
               RM_STUDIO_WATCH_MAX_HZ);
}

bool RM_StudioRegister_Shooter(const volatile float* target,
                               const volatile float* angle,
                               const volatile float* error) {
    if (target == nullptr || angle == nullptr || error == nullptr) {
        return false;
    }
    return RM_StudioRegisterWatchF32(
               "Shooter", "Target", target, "", RM_STUDIO_WATCH_REC_HZ,
               RM_STUDIO_WATCH_MAX_HZ) &&
           RM_StudioRegisterWatchF32(
               "Shooter", "Angle", angle, "", RM_STUDIO_WATCH_REC_HZ,
               RM_STUDIO_WATCH_MAX_HZ) &&
           RM_StudioRegisterWatchF32(
               "Shooter", "Error", error, "", RM_STUDIO_WATCH_REC_HZ,
               RM_STUDIO_WATCH_MAX_HZ);
}

/* ---------------- hardware registration ---------------- */

bool RM_StudioRegisterUartWrite(RM_StudioUartWriteFn write) {
    if (g_initialized || write == nullptr) {
        return false;
    }
    g_uart_write = write;
    return true;
}

bool RM_StudioRegisterClock(RM_StudioNowMsFn now_ms, RM_StudioNowUsFn now_us) {
    if (g_initialized || now_ms == nullptr) {
        return false;
    }
    g_now_ms = now_ms;
    g_now_us = now_us;
    return true;
}

bool RM_StudioRegisterVehicleState(RM_StudioVehicleStateFn fn) {
    if (g_initialized || fn == nullptr) {
        return false;
    }
    g_vehicle_state = fn;
    return true;
}

bool RM_StudioRegisterStorage(RM_StudioStorageReadFn read,
                              RM_StudioStorageEraseFn erase,
                              RM_StudioStorageWriteFn write,
                              uint32_t slot_size) {
    if (g_initialized || read == nullptr || erase == nullptr ||
        write == nullptr || slot_size < sizeof(tune::StoreHeader)) {
        return false;
    }
    g_storage_read = read;
    g_storage_erase = erase;
    g_storage_write = write;
    g_storage_slot_size = slot_size;
    return true;
}

/* ---------------- runtime ---------------- */

void RM_StudioInit(void) {
    if (g_initialized) {
        return;
    }

    tune::Registry param_registry(g_param_descs, g_param_descs + g_param_count);
    tune::StorageBackend storage = BuildStorageBackend();

    g_config_store = new (g_config_store_mem)
        tune::ConfigStore(param_registry, storage);
    g_boot_result =
        static_cast<RM_StudioBootResult>(g_config_store->Init());

    const tune::RuntimeHooks hooks{&NowMsAdapter, &VehicleStateAdapter, nullptr};
    g_tune_service = new (g_tune_service_mem)
        tune::Service(RM_STUDIO_BOARD_NAME, *g_config_store, hooks);

    const rm_studio::Clock clock{nullptr, &NowMsAdapter, &NowUsAdapter,
                                 nullptr, 0u};
    rm_studio::TraceRecorder::Global().Configure(clock);

    const rm_studio::WatchRegistry watch_registry(
        g_watch_descs, g_watch_descs + g_watch_count);
    g_monitor_service = new (g_monitor_service_mem)
        rm_studio::MonitorService(RM_STUDIO_BOARD_NAME, watch_registry, clock);

    const rm_studio::Transport transport{nullptr, &TransportTryRead,
                                         &TransportTryWrite};
    g_studio_runtime = new (g_studio_runtime_mem)
        rm_studio::StudioRuntime(transport, *g_monitor_service, g_tune_service);

    g_initialized = true;
}

void RM_Process(void) {
    if (!g_initialized || g_studio_runtime == nullptr) {
        return;
    }
    /* Always pump the runtime. Do not gate this on HasBackgroundWork(): before
     * the PC has established a session there is no background work, yet the
     * runtime still has to drain RX bytes so that the first Hello can arrive. */
    g_studio_runtime->ProcessOneSlice();
}

void RM_Studio_PushRx(const uint8_t* data, uint16_t len) {
    if (data == nullptr || len == 0u) {
        return;
    }

    uint16_t head = g_rx_head;
    const uint16_t tail = g_rx_tail;
    uint16_t dropped = 0u;

    for (uint16_t i = 0u; i < len; ++i) {
        const uint16_t next =
            static_cast<uint16_t>((head + 1u) & kRingMask);
        if (next == tail) {
            dropped = static_cast<uint16_t>(len - i);
            break;
        }
        g_rx_ring[head] = data[i];
        head = next;
    }

    g_rx_head = head;
    if (dropped != 0u) {
        g_rx_dropped = g_rx_dropped + static_cast<uint32_t>(dropped);
    }
}

bool RM_StudioIsReady(void) {
    return g_initialized;
}

uint32_t RM_StudioRxDroppedBytes(void) {
    return g_rx_dropped;
}

RM_StudioBootResult RM_StudioGetBootResult(void) {
    return g_boot_result;
}

}  // extern "C"
