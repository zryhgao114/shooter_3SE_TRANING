#ifndef RM_STUDIO_H
#define RM_STUDIO_H

#include <stdbool.h>
#include <stdint.h>

/*
 * RM Studio MCU integration facade.
 *
 * Typical startup order:
 *
 *   1. Register parameters (pointers to the real gain variables)          [optional]
 *   2. Register watch variables (pointers to the real telemetry variables) [optional]
 *   3. Register hardware hooks (clock / UART TX / storage / vehicle state) [optional]
 *   4. RM_StudioInit()
 *   5. Call RM_Process() from one low-priority task or event loop.
 *   6. Feed received UART bytes to RM_Studio_PushRx() from the RX path.
 *
 * All Register* calls must be done before RM_StudioInit(). Pointers passed to
 * Register* must stay valid for the lifetime of the firmware (normally globals
 * or static members).
 */

/* ---------------- optional compile-time configuration ---------------- */

/* 1 = provide the built-in STM32 HAL UART/clock defaults (huart10/HAL_GetTick). */
#ifndef RM_STUDIO_USE_HAL_DEFAULT
#define RM_STUDIO_USE_HAL_DEFAULT 1
#endif

/* UART handle used by the built-in HAL transport. */
#ifndef RM_STUDIO_UART_HANDLE
#define RM_STUDIO_UART_HANDLE huart10
#endif

/* Blocking HAL_UART_Transmit timeout. 100 ms covers 512 bytes at 921600 bps. */
#ifndef RM_STUDIO_UART_TX_TIMEOUT_MS
#define RM_STUDIO_UART_TX_TIMEOUT_MS 100u
#endif

/* Name reported to the PC in GetInfo. */
#ifndef RM_STUDIO_BOARD_NAME
#define RM_STUDIO_BOARD_NAME "BOARD"
#endif

/* 1 = use a small RAM double-slot storage when no Flash hooks are registered.
 * This makes Save work without a real Flash driver, but data is lost on reset.
 * Set to 0 once real storage is registered if RAM usage matters. */
#ifndef RM_STUDIO_RAM_STORAGE_FALLBACK
#define RM_STUDIO_RAM_STORAGE_FALLBACK 1
#endif
#ifndef RM_STUDIO_RAM_SLOT_BYTES
#define RM_STUDIO_RAM_SLOT_BYTES 1024u
#endif

/* Capacity of the RAM descriptor tables managed by this facade.
 * A registered watch can be catalogued even when the library limit for
 * simultaneously active subscriptions (RM_STUDIO_MAX_WATCH, default 12) is
 * lower. Subscribe requests beyond that active limit return Busy. */
#ifndef RM_STUDIO_MAX_REGISTERED_PARAMS
#define RM_STUDIO_MAX_REGISTERED_PARAMS 48
#endif
#ifndef RM_STUDIO_MAX_REGISTERED_WATCHES
#define RM_STUDIO_MAX_REGISTERED_WATCHES 48
#endif

/* Software RX ring between the UART ISR/DMA callback and RM_Process().
 * Must be a power of two. At least 1024 is recommended because one Tune frame
 * can be 512 bytes and one DMA/IDLE callback may deliver several frames.
 * The ring reserves one byte to distinguish full from empty. */
#ifndef RM_STUDIO_RX_RING_SIZE
#define RM_STUDIO_RX_RING_SIZE 2048u
#endif

/* Default watch rates used by RM_StudioRegister_* convenience functions. */
#ifndef RM_STUDIO_WATCH_REC_HZ
#define RM_STUDIO_WATCH_REC_HZ 100u
#endif
#ifndef RM_STUDIO_WATCH_MAX_HZ
#define RM_STUDIO_WATCH_MAX_HZ 500u
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------- public types ---------------- */

typedef enum {
    RM_STUDIO_WRITE_LIVE = 0,
    RM_STUDIO_WRITE_SAFE_ONLY = 1,
    RM_STUDIO_WRITE_KILL_ONLY = 2,
    RM_STUDIO_WRITE_READ_ONLY = 3
} RM_StudioWritePolicy;

typedef enum {
    RM_STUDIO_VEHICLE_KILL = 0,
    RM_STUDIO_VEHICLE_SAFE = 1,
    RM_STUDIO_VEHICLE_ARMED = 2,
    RM_STUDIO_VEHICLE_RUNNING = 3,
    RM_STUDIO_VEHICLE_FAULT = 4
} RM_StudioVehicleState;

typedef enum {
    RM_STUDIO_BOOT_LOADED = 0,
    RM_STUDIO_BOOT_INITIALIZED_FACTORY = 1,
    RM_STUDIO_BOOT_SCHEMA_RESET = 2,
    RM_STUDIO_BOOT_FACTORY_DEFAULTS_UPDATED = 3,
    RM_STUDIO_BOOT_STORAGE_ERROR = 4,
    RM_STUDIO_BOOT_NOT_RUN = 5
} RM_StudioBootResult;

typedef enum {
    RM_STUDIO_WATCH_F32 = 1,
    RM_STUDIO_WATCH_I32 = 2,
    RM_STUDIO_WATCH_U32 = 3,
    RM_STUDIO_WATCH_BOOL = 4,
    RM_STUDIO_WATCH_I16 = 5,
    RM_STUDIO_WATCH_U16 = 6,
    RM_STUDIO_WATCH_I8 = 7,
    RM_STUDIO_WATCH_U8 = 8
} RM_StudioWatchType;

/* UART TX. Return true only when the whole frame was accepted (blocking send,
 * or a DMA/IT send that copied the frame into its own buffer). The library
 * retries from the beginning if this returns false. */
typedef bool (*RM_StudioUartWriteFn)(const uint8_t* data, uint16_t len);

typedef uint32_t (*RM_StudioNowMsFn)(void);
typedef uint32_t (*RM_StudioNowUsFn)(void);
typedef RM_StudioVehicleState (*RM_StudioVehicleStateFn)(void);

/* Flash backend callbacks. slot is 0 or 1. offset/len address the slot. */
typedef bool (*RM_StudioStorageReadFn)(uint8_t slot, uint32_t offset,
                                       void* dst, uint32_t len);
typedef bool (*RM_StudioStorageEraseFn)(uint8_t slot);
typedef bool (*RM_StudioStorageWriteFn)(uint8_t slot, uint32_t offset,
                                        const void* src, uint32_t len);

/* ---------------- parameter registration ---------------- */

/* The factory default is the value of *value at registration time, so call
 * these after the application's initial gains have been assigned. */
bool RM_StudioRegisterParamF32(const char* component, const char* name,
                               float* value, float min_value, float max_value,
                               float step, float max_step,
                               RM_StudioWritePolicy policy);
bool RM_StudioRegisterParamI32(const char* component, const char* name,
                               int32_t* value, float min_value,
                               float max_value, float step, float max_step,
                               RM_StudioWritePolicy policy);
bool RM_StudioRegisterParamU32(const char* component, const char* name,
                               uint32_t* value, float min_value,
                               float max_value, float step, float max_step,
                               RM_StudioWritePolicy policy);
bool RM_StudioRegisterParamBool(const char* component, const char* name,
                                bool* value, RM_StudioWritePolicy policy);

/* Convenience groups matching the original RM_Studio.cpp layout:
 *   Gimbal : "Yaw.kp"/"Yaw.ki"/"Yaw.kd", "Pitch.kp...", PIDs live in
 *            component "Gimbal", names "Yaw.kp".."Pitch.kd".
 *   Dial   : component "Dial", names "kp"/"ki"/"kd".
 *   Shooter: component "Shooter", names "kp"/"ki"/"kd".
 * Ranges/steps: kp 0..500 step 0.1, ki/kd 0..10 step 0.01, no max_step. */
bool RM_StudioRegisterYawParams(float* kp, float* ki, float* kd,
                                RM_StudioWritePolicy policy);
bool RM_StudioRegisterPitchParams(float* kp, float* ki, float* kd,
                                  RM_StudioWritePolicy policy);
bool RM_StudioRegisterDialParams(float* kp, float* ki, float* kd,
                                 RM_StudioWritePolicy policy);
bool RM_StudioRegisterShooterParams(float* kp, float* ki, float* kd,
                                    RM_StudioWritePolicy policy);

/* Position/Speed loop variants. The two loops of the same motor need distinct
 * component.name IDs, otherwise the second registration is rejected as a
 * duplicate. Names used here:
 *   Gimbal: "YawPos.kp/ki/kd", "YawSpd.kp/ki/kd",
 *           "PitchPos.kp/ki/kd", "PitchSpd.kp/ki/kd"
 *   Dial:   component "Dial", "Pos.kp/ki/kd", "Spd.kp/ki/kd"
 * Same ranges as the helpers above. */
bool RM_StudioRegisterYawParams_Position(float* kp, float* ki, float* kd,
                                         RM_StudioWritePolicy policy);
bool RM_StudioRegisterYawParams_Speed(float* kp, float* ki, float* kd,
                                      RM_StudioWritePolicy policy);
bool RM_StudioRegisterPitchParams_Position(float* kp, float* ki, float* kd,
                                           RM_StudioWritePolicy policy);
bool RM_StudioRegisterPitchParams_Speed(float* kp, float* ki, float* kd,
                                        RM_StudioWritePolicy policy);
bool RM_StudioRegisterDialParams_Position(float* kp, float* ki, float* kd,
                                          RM_StudioWritePolicy policy);
bool RM_StudioRegisterDialParams_Speed(float* kp, float* ki, float* kd,
                                       RM_StudioWritePolicy policy);

/* Indexed shooter friction-wheel speed loop, 1-based index 1..3.
 * Registers component "Shooter" names "Fric1.kp".."Fric3.kd". */
bool RM_StudioRegisterShooterParamsAt(uint8_t motor_index, float* kp,
                                      float* ki, float* kd,
                                      RM_StudioWritePolicy policy);

/* ---------------- watch registration ---------------- */

/* Generic registration: pass the pointer to the real variable and its type.
 * Use this when the field type is not float (for example uint8_t flags or
 * bool switches). The pointer must stay valid for the firmware lifetime. */
bool RM_StudioRegisterWatch(const char* group, const char* name,
                            const volatile void* value, RM_StudioWatchType type,
                            const char* unit, uint16_t recommended_hz,
                            uint16_t max_hz);

bool RM_StudioRegisterWatchF32(const char* group, const char* name,
                               const volatile float* value, const char* unit,
                               uint16_t recommended_hz, uint16_t max_hz);
bool RM_StudioRegisterWatchBool(const char* group, const char* name,
                                const volatile bool* value, const char* unit,
                                uint16_t recommended_hz, uint16_t max_hz);
bool RM_StudioRegisterWatchI8(const char* group, const char* name,
                              const volatile int8_t* value, const char* unit,
                              uint16_t recommended_hz, uint16_t max_hz);
bool RM_StudioRegisterWatchU8(const char* group, const char* name,
                              const volatile uint8_t* value, const char* unit,
                              uint16_t recommended_hz, uint16_t max_hz);
bool RM_StudioRegisterWatchI16(const char* group, const char* name,
                               const volatile int16_t* value, const char* unit,
                               uint16_t recommended_hz, uint16_t max_hz);
bool RM_StudioRegisterWatchU16(const char* group, const char* name,
                               const volatile uint16_t* value,
                               const char* unit, uint16_t recommended_hz,
                               uint16_t max_hz);
bool RM_StudioRegisterWatchI32(const char* group, const char* name,
                               const volatile int32_t* value, const char* unit,
                               uint16_t recommended_hz, uint16_t max_hz);
bool RM_StudioRegisterWatchU32(const char* group, const char* name,
                               const volatile uint32_t* value,
                               const char* unit, uint16_t recommended_hz,
                               uint16_t max_hz);

/* Original API shape: register the three telemetry variables of one axis. */
bool RM_StudioRegister_Yaw(const volatile float* target,
                           const volatile float* angle,
                           const volatile float* error);
bool RM_StudioRegister_Pitch(const volatile float* target,
                             const volatile float* angle,
                             const volatile float* error);
bool RM_StudioRegister_Dial(const volatile float* target,
                            const volatile float* angle,
                            const volatile float* error);
bool RM_StudioRegister_Shooter(const volatile float* target,
                               const volatile float* angle,
                               const volatile float* error);

/* ---------------- hardware registration (before Init) ---------------- */

bool RM_StudioRegisterUartWrite(RM_StudioUartWriteFn write);
bool RM_StudioRegisterClock(RM_StudioNowMsFn now_ms, RM_StudioNowUsFn now_us);
bool RM_StudioRegisterVehicleState(RM_StudioVehicleStateFn fn);
bool RM_StudioRegisterStorage(RM_StudioStorageReadFn read,
                              RM_StudioStorageEraseFn erase,
                              RM_StudioStorageWriteFn write,
                              uint32_t slot_size);

/* ---------------- runtime ---------------- */

void RM_StudioInit(void);
void RM_Process(void);

/* Push received bytes into the software RX ring. Safe to call from the UART
 * ISR / DMA IDLE callback. Do not call RM_Process() from the same ISR. */
void RM_Studio_PushRx(const uint8_t* data, uint16_t len);

bool RM_StudioIsReady(void);
uint32_t RM_StudioRxDroppedBytes(void);
RM_StudioBootResult RM_StudioGetBootResult(void);

#ifdef __cplusplus
}
#endif

#endif /* RM_STUDIO_H */
