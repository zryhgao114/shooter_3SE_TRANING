#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <vector>

#include "tune/frame.hpp"
#include "tune/service.hpp"
#include "rm_studio/monitor_frame.hpp"
#include "rm_studio/monitor_service.hpp"

extern "C" {
#include "system.h"
#include "statemachine.h"
#include "DM4310_pitch.h"
#include "DJI3508.h"
#include "DM4310.h"
#include "DM6006.h"
#include "RM_studio_task.h"
#include "RM_Studio.h"
#include "main.h"
RC_Ctrl_t rc_ctrl;
volatile float g_data_collect_input;
volatile uint32_t g_data_collect_elapsed_ms;
volatile uint32_t g_data_collect_tx_errors;
CAN_Instance_t CAN_Instance[CAN_COUNT];
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart10;
DWT_Type test_dwt;
CoreDebug_Type test_coredebug;
uint32_t SystemCoreClock = 480000000U;
extern volatile uint32_t g_rm_studio_register_failures;
/* MinGW PE cannot resolve the ELF-style linker section bounds used by the
   optional linker registries; RM_Studio.cpp registers at runtime instead. */
extern const unsigned char __start_rm_tune_params[1] = {0};
extern const unsigned char __stop_rm_tune_params[1] = {0};
extern const unsigned char __start_rm_studio_watch[1] = {0};
extern const unsigned char __stop_rm_studio_watch[1] = {0};
extern const unsigned char __start_rm_studio_trace[1] = {0};
extern const unsigned char __stop_rm_studio_trace[1] = {0};
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);
}

/* ---------------- fake HAL / RTOS ---------------- */
static uint32_t tick;
static uint8_t *rx_byte;
static std::vector<uint8_t> tx_bytes;
static uint32_t primask_stub;

extern "C" {
TickType_t xTaskGetTickCount(void) { return tick; }
TickType_t xTaskGetTickCountFromISR(void) { return tick; }
void vTaskDelay(TickType_t delta) { tick += delta; }
uint32_t HAL_GetTick(void) { return tick; }
void Remote_Get(RC_Ctrl_t *rc) { *rc = rc_ctrl; }
BaseType_t xQueueSend(QueueHandle_t q, const void *p, TickType_t wait)
{
    (void)q; (void)p; (void)wait;
    return pdPASS;
}
int HAL_UART_Receive_IT(UART_HandleTypeDef *uart, uint8_t *data, uint16_t len)
{
    assert(uart == &huart10 && len == 1);
    rx_byte = data;
    uart->RxState = HAL_UART_STATE_BUSY;
    return HAL_OK;
}
int HAL_UART_Transmit(UART_HandleTypeDef *uart, uint8_t *data, uint16_t len, uint32_t timeout)
{
    (void)timeout;
    assert(uart == &huart10 && data != nullptr);
    tx_bytes.insert(tx_bytes.end(), data, data + len);
    return HAL_OK;
}
int HAL_UART_Transmit_IT(UART_HandleTypeDef *uart, uint8_t *data, uint16_t len)
{
    (void)uart; (void)data; (void)len;
    return HAL_OK;
}
void osDelay(uint32_t ms) { tick += ms; }
uint32_t __get_PRIMASK(void) { return primask_stub; }
void __disable_irq(void) { primask_stub = 1U; }
void __set_PRIMASK(uint32_t v) { primask_stub = v; }
}

/* ---------------- protocol helpers ---------------- */
struct Reply { bool monitor; uint8_t cmd; uint16_t seq; std::vector<uint8_t> data; };
static std::vector<Reply> replies;
static std::map<unsigned, float> sampled_floats;
static tune::FrameParser tune_parser;
static rm_studio::MonitorFrameParser monitor_parser;
static size_t tx_parsed;

static void tune_received(const tune::FrameView &frame, void *)
{
    replies.push_back({false, frame.command, frame.sequence,
                       {frame.payload, frame.payload + frame.payload_len}});
}
static void monitor_received(const rm_studio::MonitorFrameView &frame, void *)
{
    replies.push_back({true, frame.command, frame.sequence,
                       {frame.payload, frame.payload + frame.payload_len}});
    if (frame.command == static_cast<uint8_t>(rm_studio::MonitorCommand::Sample))
    {
        assert(frame.payload_len >= 5 && frame.payload_len == 5U + frame.payload[0] * 10U);
        for (unsigned i = 0; i < frame.payload[0]; ++i)
        {
            const uint8_t *sample = frame.payload + 5 + i * 10;
            if (sample[1] == static_cast<uint8_t>(rm_studio::WatchType::F32))
            {
                float value;
                std::memcpy(&value, sample + 2, 4);
                sampled_floats[sample[0]] = value;
            }
        }
    }
}

static void advance(unsigned ms = 1)
{
    for (unsigned step = 0; step < ms; ++step)
    {
        ++tick;
        test_dwt.CYCCNT += 480000U;
        RM_Process();
        if (tx_bytes.size() > tx_parsed)
        {
            const uint8_t *data = tx_bytes.data() + tx_parsed;
            const size_t len = tx_bytes.size() - tx_parsed;
            tx_parsed = tx_bytes.size();
            std::vector<uint8_t> copy(data, data + len);
            tune_parser.Consume(copy.data(), copy.size(), tune_received, nullptr);
            monitor_parser.Consume(copy.data(), copy.size(), monitor_received, nullptr);
        }
    }
}

static void rx(const std::vector<uint8_t> &bytes)
{
    for (uint8_t byte : bytes)
    {
        assert(rx_byte);
        *rx_byte = byte;
        huart10.RxState = HAL_UART_STATE_READY;
        HAL_UART_RxCpltCallback(&huart10);
    }
}

static std::vector<uint8_t> request(bool monitor, uint8_t cmd, uint16_t seq,
                                    const std::vector<uint8_t> &payload = {})
{
    uint8_t buffer[512];
    const auto size = monitor
        ? rm_studio::EncodeMonitorFrame(cmd, seq, payload.data(),
              static_cast<uint16_t>(payload.size()), buffer, sizeof(buffer))
        : tune::EncodeFrame(cmd, seq, payload.data(),
              static_cast<uint16_t>(payload.size()), buffer, sizeof(buffer));
    assert(size);
    return {buffer, buffer + size};
}

static std::vector<uint8_t> exchange(bool monitor, uint8_t cmd,
                                     const std::vector<uint8_t> &payload = {})
{
    static uint16_t seq = 100;
    const uint16_t current = seq++;
    rx(request(monitor, cmd, current, payload));
    for (unsigned ms = 0; ms < 200; ++ms)
    {
        advance();
        for (const auto &reply : replies)
        {
            if (reply.monitor == monitor && reply.seq == current &&
                reply.cmd == static_cast<uint8_t>(cmd | 0x80U))
            {
                return reply.data;
            }
        }
    }
    assert(false && "No protocol response");
    return {};
}

static uint32_t get32(const uint8_t *p)
{
    return p[0] | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}

static std::vector<uint8_t> id_payload(uint32_t id)
{
    return {uint8_t(id), uint8_t(id >> 8), uint8_t(id >> 16), uint8_t(id >> 24)};
}

static std::vector<uint32_t> catalog()
{
    std::vector<uint32_t> ids;
    unsigned total = 0;
    do
    {
        std::vector<uint8_t> payload = {uint8_t(ids.size()), uint8_t(ids.size() >> 8), 10};
        const auto response = exchange(true, uint8_t(rm_studio::MonitorCommand::CatalogPage), payload);
        assert(response.size() >= 4 && response[0] == 0);
        total = response[1] | (unsigned(response[2]) << 8);
        assert(response[3] > 0);
        size_t offset = 4;
        for (unsigned i = 0; i < response[3]; ++i)
        {
            assert(offset + 12 <= response.size());
            ids.push_back(get32(response.data() + offset));
            const size_t group_len = response[offset + 9];
            const size_t name_len = response[offset + 10];
            const size_t unit_len = response[offset + 11];
            offset += 12 + group_len + name_len + unit_len;
            assert(offset <= response.size());
        }
        assert(offset == response.size());
    } while (ids.size() < total);
    return ids;
}

int main()
{
    rc_ctrl.online = 1;
    rc_ctrl.armed = 1;
    rc_ctrl.rc.s1 = rc_ctrl.rc.s2 = RC_SW_UP;
    StateInit();
    MotorInit();
    for (uint32_t i = 0; i < CAN_COUNT; ++i)
    {
        CAN_Instance[i].tx_queue = reinterpret_cast<QueueHandle_t>(uintptr_t(i + 1));
    }
    Gymba_Init();
    Shoot_Init();
    StateUpdate();
    Gymba_Release();
    Shoot_Block();

    RM_StudioBoardInit();
    assert(RM_StudioIsReady() && g_rm_studio_register_failures == 0U);

    const auto ignored_hello = request(false, uint8_t(tune::Command::Hello), 99);
    for (uint8_t byte : ignored_hello)
    {
        *rx_byte = byte;
        HAL_UART_RxCpltCallback(&huart1);
    }
    advance();
    assert(tx_bytes.empty() && replies.empty());

    /* tune + monitor Hello */
    const auto tune_hello = exchange(false, uint8_t(tune::Command::Hello));
    assert(!tune_hello.empty() && tune_hello[0] == 0);
    const auto mon_hello = exchange(true, uint8_t(rm_studio::MonitorCommand::Hello));
    assert(!mon_hello.empty() && mon_hello[0] == 0);

    /* catalog exposes registered params/watches (pitch DM4310 blocks included) */
    const auto ids = catalog();
    assert(ids.size() == (COLLECET_FLAG == 0 ? 42U : 3U));
    std::printf("studio catalog: %zu entries\n", ids.size());

    /* watch subscription: pitch angle reflects DM4310_Pitch.realangle */
    float *watched;
    uint32_t pitch_id;
#if COLLECET_FLAG == 0
    watched = &DM4310_Pitch.realangle;
    pitch_id = rm_studio::StableWatchId("Gimbal", "Pitch.Angle");
#else
    watched = const_cast<float *>(&g_data_collect_input);
    pitch_id = rm_studio::StableWatchId("DataCollect", "Input");
#endif
    *watched = 1.25f;
    auto sub_payload = id_payload(pitch_id);
    sub_payload.push_back(20);   /* max rate Hz */
    sub_payload.push_back(0);    /* flags */
    const auto sub = exchange(true, uint8_t(rm_studio::MonitorCommand::Subscribe), sub_payload);
    assert(!sub.empty() && sub[0] == 0);
    const unsigned slot = sub[1];
    for (unsigned i = 0; i < 150; ++i)
    {
        if (i == 60) *watched = 2.5f;
        advance();
    }
    assert(sampled_floats.count(slot) != 0);
    assert(sampled_floats[slot] == 2.5f);
    *watched = 0.0f;

    /* disconnect monitor subscriptions cleanly */
    const auto clear = exchange(true, uint8_t(rm_studio::MonitorCommand::ClearSubscriptions));
    assert(!clear.empty() && clear[0] == 0);

    std::printf("PASS: RM Studio mode %d, tune/monitor handshake, "
                "%zu catalog entries, watch sampling\n", COLLECET_FLAG, ids.size());
    return 0;
}
