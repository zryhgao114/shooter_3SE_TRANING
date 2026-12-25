#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdint.h>

#include "system.h"
#include "can.h"
#include "fdcan.h"
#include "DM4310_pitch.h"
#include "DJI3508.h"
#include "DM4310.h"
#include "DM6006.h"
#include "safety.h"

/* ---------------- fake FDCAN HAL ---------------- */
FDCAN_HandleTypeDef hfdcan1;
FDCAN_HandleTypeDef hfdcan2;
FDCAN_HandleTypeDef hfdcan3;
static FDCAN_TxHeaderTypeDef last_tx_header;
static HAL_StatusTypeDef tx_result = HAL_OK;
static uint32_t bus_off[CAN_COUNT];
static int abort_calls;
static int start_h3, notify_h3, wm_h3, global_h3;
static FDCAN_HandleTypeDef *last_tx_bus;
static CAN_TxFrame_t queued_tx;
static QueueHandle_t pending_queue;
RC_Ctrl_t rc_ctrl;
void Remote_Get(RC_Ctrl_t *out) { *out = rc_ctrl; }

typedef struct { FDCAN_HandleTypeDef *h; FDCAN_FilterTypeDef f; } FilterRec;
static FilterRec filters[16];
static int filter_n;

typedef struct {
    FDCAN_HandleTypeDef *h;
    uint32_t fifo, id, length, type;
    uint8_t data[8];
} RxItem;
static RxItem rxq[32];
static int rxq_n;

static int start_h1, start_h2, stop_calls, notify_h1, notify_h2, wm_h1, wm_h2, global_h1, global_h2, tx_calls;

static void reset_hal(void)
{
    filter_n = 0;
    rxq_n = 0;
    start_h1 = start_h2 = stop_calls = notify_h1 = notify_h2 = 0;
    wm_h1 = wm_h2 = global_h1 = global_h2 = tx_calls = 0;
    memset(&hfdcan1, 0, sizeof(hfdcan1));
    memset(&hfdcan2, 0, sizeof(hfdcan2));
    memset(&hfdcan3, 0, sizeof(hfdcan3));
    start_h3 = notify_h3 = wm_h3 = global_h3 = abort_calls = 0;
}

void HAL_NVIC_SetPriority(int irq, uint32_t pre, uint32_t sub) { (void)irq; (void)pre; (void)sub; }
void HAL_NVIC_EnableIRQ(int irq) { (void)irq; }
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h)
{
    if (h == &hfdcan1) ++start_h1;
    else if (h == &hfdcan2) ++start_h2;
    else if (h == &hfdcan3) ++start_h3;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_Stop(FDCAN_HandleTypeDef *h) { (void)h; ++stop_calls; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_AbortTxRequest(FDCAN_HandleTypeDef *h, uint32_t buffers)
{
    (void)h;
    assert(buffers == 0xFFFFFFFFU);
    ++abort_calls;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *h, uint32_t it, uint32_t buf)
{
    (void)buf;
    if (h == &hfdcan1 && it == FDCAN_IT_RX_FIFO0_NEW_MESSAGE) ++notify_h1;
    if (h == &hfdcan2 && it == FDCAN_IT_RX_FIFO1_NEW_MESSAGE) ++notify_h2;
    if (h == &hfdcan3 && it == FDCAN_IT_RX_FIFO1_NEW_MESSAGE) ++notify_h3;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *h, FDCAN_FilterTypeDef *f)
{
    assert(filter_n < 16);
    filters[filter_n].h = h;
    filters[filter_n].f = *f;
    ++filter_n;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ConfigFifoWatermark(FDCAN_HandleTypeDef *h, uint32_t fifo, uint32_t wm)
{
    (void)wm;
    if (h == &hfdcan1 && fifo == FDCAN_CFG_RX_FIFO0) ++wm_h1;
    if (h == &hfdcan2 && fifo == FDCAN_CFG_RX_FIFO1) ++wm_h2;
    if (h == &hfdcan3 && fifo == FDCAN_CFG_RX_FIFO1) ++wm_h3;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h, uint32_t a, uint32_t b, uint32_t c, uint32_t d)
{
    assert(a == (h == &hfdcan2 ? FDCAN_ACCEPT_IN_RX_FIFO1 : FDCAN_REJECT));
    assert(b == FDCAN_REJECT && c == FDCAN_REJECT_REMOTE && d == FDCAN_REJECT_REMOTE);
    if (h == &hfdcan1) ++global_h1;
    if (h == &hfdcan2) ++global_h2;
    if (h == &hfdcan3) ++global_h3;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_GetProtocolStatus(FDCAN_HandleTypeDef *h, FDCAN_ProtocolStatusTypeDef *s)
{
    s->BusOff = bus_off[h == &hfdcan1 ? 0 : h == &hfdcan2 ? 1 : 2];
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h, uint32_t fifo, FDCAN_RxHeaderTypeDef *hdr, uint8_t *data)
{
    for (int i = 0; i < rxq_n; ++i)
    {
        if (rxq[i].h == h && rxq[i].fifo == fifo)
        {
            hdr->Identifier = rxq[i].id;
            hdr->IdType = FDCAN_STANDARD_ID;
            hdr->RxFrameType = rxq[i].type;
            hdr->DataLength = rxq[i].length;
            memcpy(data, rxq[i].data, rxq[i].length);
            for (int j = i + 1; j < rxq_n; ++j) rxq[j - 1] = rxq[j];
            --rxq_n;
            return HAL_OK;
        }
    }
    return HAL_ERROR;
}
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h, FDCAN_TxHeaderTypeDef *hdr, uint8_t *data)
{
    (void)data;
    last_tx_bus = h;
    last_tx_header = *hdr;
    ++tx_calls;
    return tx_result;
}

/* FreeRTOS queue stubs */
static int dummy_queue[8];
QueueHandle_t xQueueCreate(UBaseType_t len, UBaseType_t item_size)
{
    (void)len; (void)item_size;
    static int idx = 0;
    return (QueueHandle_t)&dummy_queue[(idx++) & 7];
}
QueueSetHandle_t xQueueCreateSet(UBaseType_t len) { (void)len; return (QueueSetHandle_t)&dummy_queue[1]; }
BaseType_t xQueueAddToSet(QueueHandle_t q, QueueSetHandle_t set) { (void)q; (void)set; return pdPASS; }
BaseType_t xQueueSend(QueueHandle_t q, const void *item, TickType_t wait)
{
    (void)wait;
    assert(pending_queue == NULL);
    pending_queue = q;
    queued_tx = *(const CAN_TxFrame_t *)item;
    return pdPASS;
}
BaseType_t xQueueReceive(QueueHandle_t q, void *item, TickType_t wait)
{
    (void)wait;
    if (q != pending_queue || pending_queue == NULL) return pdFALSE;
    *(CAN_TxFrame_t *)item = queued_tx;
    pending_queue = NULL;
    return pdPASS;
}
QueueSetMemberHandle_t xQueueSelectFromSet(QueueSetHandle_t set, TickType_t wait)
{
    (void)set; (void)wait;
    return pending_queue;
}
TickType_t xTaskGetTickCount(void) { return 0U; }

static void push_rx(FDCAN_HandleTypeDef *h, uint32_t fifo, uint32_t id, const uint8_t data[8])
{
    assert(rxq_n < 32);
    rxq[rxq_n].h = h;
    rxq[rxq_n].fifo = fifo;
    rxq[rxq_n].id = id;
    rxq[rxq_n].length = FDCAN_DLC_BYTES_8;
    rxq[rxq_n].type = FDCAN_DATA_FRAME;
    memcpy(rxq[rxq_n].data, data, 8);
    ++rxq_n;
}

static uint16_t f2u(float x, float mn, float mx, unsigned bits)
{
    if (x < mn) x = mn;
    if (x > mx) x = mx;
    return (uint16_t)((x - mn) * ((float)((1U << bits) - 1U)) / (mx - mn));
}

/* DM4310 MIT feedback: 16-bit position uses the motor's symmetric +/-PMAX. */
static void dm_fb(uint8_t id_nibble, float p_max, float pos, float vel, uint8_t out[8])
{
    const uint16_t p = f2u(pos, -p_max, p_max, 16);
    const uint16_t v = f2u(vel, -30.0f, 30.0f, 12);
    memset(out, 0, 8);
    out[0] = (uint8_t)id_nibble;
    out[1] = (uint8_t)(p >> 8);
    out[2] = (uint8_t)p;
    out[3] = (uint8_t)(v >> 4);
    out[4] = (uint8_t)((v & 0x0FU) << 4);
    out[6] = 25;
    out[7] = 25;
}

static void near(float value, float expected, float tol)
{
    if (!(isfinite(value) && fabsf(value - expected) <= tol))
    {
        fprintf(stderr, "MISMATCH: got %.6f expected %.6f tol %.6f\n", value, expected, tol);
        assert(0);
    }
}

int main(void)
{
    /* ---------------- CANInit: topology + filters ---------------- */
    MotorInit();
    Safety_Init();
    reset_hal();
    CANInit();

    assert(g_can_start_error == 0U);
    assert(start_h1 == 1 && start_h2 == 1 && start_h3 == 1);
    assert(notify_h1 == 1 && notify_h2 == 1 && notify_h3 == 1);
    assert(wm_h1 == 1 && wm_h2 == 1 && wm_h3 == 1);
    assert(global_h1 == 1 && global_h2 == 1 && global_h3 == 1);
    assert(stop_calls == 0);
    assert(CAN_Instance[0].can == &hfdcan1 && CAN_Instance[0].rx_fifo == FDCAN_RX_FIFO0);
    assert(CAN_Instance[1].can == &hfdcan2 && CAN_Instance[1].rx_fifo == FDCAN_RX_FIFO1);
    assert(CAN_Instance[0].tx_queue != CAN_Instance[1].tx_queue);
    assert(CAN_Instance[2].can == &hfdcan3 && CAN_Instance[2].rx_fifo == FDCAN_RX_FIFO1);
    assert(CAN_Instance[2].tx_queue != CAN_Instance[0].tx_queue);
    assert(CAN_Instance[2].tx_queue != CAN_Instance[1].tx_queue);

    /* topology: CAN1 = yaw 0x17 + friction 0x200/mask 0x700 (FIFO0)
     *           CAN2 = pitch 0x16; CAN3 = dial 0x18 (FIFO1) */
    assert(filter_n == 4);
    int f_yaw = -1, f_fric = -1, f_pitch = -1, f_dial = -1;
    for (int i = 0; i < filter_n; ++i)
    {
        const FilterRec *r = &filters[i];
        assert(r->f.FilterType == FDCAN_FILTER_MASK && r->f.IdType == FDCAN_STANDARD_ID);
        if (r->h == &hfdcan1)
        {
            assert(r->f.FilterConfig == FDCAN_FILTER_TO_RXFIFO0);
            if (r->f.FilterID1 == GIMBAL_YAW_FEEDBACK_ID) f_yaw = i;
            if (r->f.FilterID1 == SHOOTER_FRIC_TX_ID) f_fric = i;
        }
        else
        {
            assert(r->f.FilterConfig == FDCAN_FILTER_TO_RXFIFO1);
            if (r->h == &hfdcan2 && r->f.FilterID1 == GIMBAL_PITCH_FEEDBACK_ID) f_pitch = i;
            if (r->h == &hfdcan3 && r->f.FilterID1 == DIAL_FEEDBACK_ID) f_dial = i;
        }
    }
    assert(f_yaw >= 0 && f_fric >= 0 && f_pitch >= 0 && f_dial >= 0);
    assert(filters[f_yaw].f.FilterID2 == 0x7FFU);
    assert(filters[f_fric].f.FilterID2 == (SHOOTER_FRIC_MASK & 0x7FFU));
    assert(filters[f_pitch].f.FilterID2 == 0x7FFU);
    assert(filters[f_dial].f.FilterID2 == 0x7FFU);

    uint8_t frame[8];

    /* ---------------- RX FIFO0 (CAN1): yaw + 3 friction wheels ---------------- */
    memset(frame, 0, sizeof(frame));
    {
        const uint16_t p = f2u(0.25f, -12.5f, 12.5f, 16);
        frame[0] = 0x07U;
        frame[1] = (uint8_t)(p >> 8);
        frame[2] = (uint8_t)p;
    }
    push_rx(&hfdcan1, FDCAN_RX_FIFO0, GIMBAL_YAW_FEEDBACK_ID, frame);
    HAL_FDCAN_RxFifo0Callback(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    assert(DM6006.feedback.FrameCounter == 1U);
    near(DM6006.realangle, 0.25f, 0.001f);

    /* noise flag only (no NEW_MESSAGE bit) must be ignored */
    push_rx(&hfdcan1, FDCAN_RX_FIFO0, GIMBAL_YAW_FEEDBACK_ID, frame);
    HAL_FDCAN_RxFifo0Callback(&hfdcan1, 0U);
    assert(DM6006.feedback.FrameCounter == 1U);

    /* callback bound to hfdcan2 must not consume hfdcan1 frames */
    HAL_FDCAN_RxFifo0Callback(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    assert(DM6006.feedback.FrameCounter == 1U && rxq_n == 1);

    /* friction feedback 0x201..0x203 -> DJI3508[0..2] */
    for (int i = 0; i < 3; ++i)
    {
        int16_t rpm = (int16_t)(1000 * (i + 1));
        memset(frame, 0, 8);
        frame[2] = (uint8_t)((uint16_t)rpm >> 8);
        frame[3] = (uint8_t)(rpm & 0xFF);
        push_rx(&hfdcan1, FDCAN_RX_FIFO0, SHOOTER_FRIC_TX_ID + 1U + (uint32_t)i, frame);
    }
    HAL_FDCAN_RxFifo0Callback(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    for (int i = 0; i < 3; ++i)
    {
        assert(DJI3508[i].feedback.FrameCounter == 1U);
        const float expect = (float)(1000 * (i + 1)) / 60.0f * 2.0f * 3.1415926535f / 19.0f;
        near(DJI3508[i].realrotationrate, expect, 0.02f);
    }
    assert(rxq_n == 0);

    /* out-of-range friction ids must not be dispatched by the handler */
    Can1Received_infoHandle(SHOOTER_FRIC_TX_ID, frame);          /* 0x200 */
    Can1Received_infoHandle(SHOOTER_FRIC_TX_ID + 4U, frame);     /* 0x204 */
    assert(DJI3508[0].feedback.FrameCounter == 1U);

    /* pitch frames are no longer accepted on CAN1 after the rewire */
    dm_fb((uint8_t)(GIMBAL_PITCH_MOTOR_ID & 0x0FU), PITCH_DM_P_MAX, 0.5f, 1.0f, frame);
    Can1Received_infoHandle(GIMBAL_PITCH_FEEDBACK_ID, frame);
    assert(DM4310_Pitch.feedback.FrameCounter == 0U);

    /* ---------------- RX FIFO1: CAN2 pitch, CAN3 dial ---------------- */
    dm_fb((uint8_t)(GIMBAL_PITCH_MOTOR_ID & 0x0FU), PITCH_DM_P_MAX, 0.5f, 1.0f, frame);
    push_rx(&hfdcan2, FDCAN_RX_FIFO1, GIMBAL_PITCH_FEEDBACK_ID, frame);
    dm_fb((uint8_t)(DIAL_MOTOR_ID & 0x0FU), DIAL_P_MAX, -0.4f, 0.0f, frame);
    push_rx(&hfdcan3, FDCAN_RX_FIFO1, DIAL_FEEDBACK_ID, frame);
    HAL_FDCAN_RxFifo1Callback(&hfdcan1, FDCAN_IT_RX_FIFO1_NEW_MESSAGE);  /* wrong controller */
    assert(rxq_n == 2);
    HAL_FDCAN_RxFifo1Callback(&hfdcan2, FDCAN_IT_RX_FIFO1_NEW_MESSAGE);
    assert(rxq_n == 1 && DM4310.feedback.FrameCounter == 0U);
    HAL_FDCAN_RxFifo1Callback(&hfdcan3, 0U);
    assert(rxq_n == 1);
    HAL_FDCAN_RxFifo1Callback(&hfdcan3, FDCAN_IT_RX_FIFO1_NEW_MESSAGE);
    assert(rxq_n == 0);
    assert(DM4310_Pitch.feedback.FrameCounter == 1U);
    near(DM4310_Pitch.realangle, 0.5f, 0.001f);
    near(DM4310_Pitch.realrotationrate, 1.0f, 0.02f);
    assert(DM4310.feedback.FrameCounter == 1U);
    /* PMAX=106.814 时 16 位反馈量化步长约 0.00326rad；DIAL_DIRECTION=-1 时机构坐标取反 */
    near(DM4310.realangle, 0.4f, 0.007f);

    /* id from the other bus must not be routed */
    dm_fb((uint8_t)(DIAL_MOTOR_ID & 0x0FU), DIAL_P_MAX, 0.7f, 0.0f, frame);
    Can1Received_infoHandle(DIAL_FEEDBACK_ID, frame);
    Can2Received_infoHandle(DIAL_FEEDBACK_ID, frame);
    Can3Received_infoHandle(GIMBAL_PITCH_FEEDBACK_ID, frame);
    assert(DM4310.feedback.FrameCounter == 1U);
    dm_fb(0x07U, 12.5f, 0.7f, 0.0f, frame);
    Can2Received_infoHandle(GIMBAL_YAW_FEEDBACK_ID, frame);
    assert(DM6006.feedback.FrameCounter == 2U); /* second frame was queued behind friction */

    /* dispatch relies on the exact feedback CAN ID; data[0] ID nibble is not re-checked */
    dm_fb(0x02U, PITCH_DM_P_MAX, 0.7f, 0.0f, frame);
    Can2Received_infoHandle(GIMBAL_PITCH_FEEDBACK_ID, frame);
    assert(DM4310_Pitch.feedback.FrameCounter == 2U);
    dm_fb(0x02U, DIAL_P_MAX, 0.7f, 0.0f, frame);
    Can3Received_infoHandle(DIAL_FEEDBACK_ID, frame);
    assert(DM4310.feedback.FrameCounter == 2U);

    /* Master ID 不是 0x16 时兜底：反馈字节低 4 位是电机 ID(6) 的未知 ID 认领为 pitch */
    {
        const uint32_t pc = DM4310_Pitch.feedback.FrameCounter;
        dm_fb(0x06U, PITCH_DM_P_MAX, 0.8f, 0.0f, frame);
        Can2Received_infoHandle(0x26U, frame);
        assert(DM4310_Pitch.feedback.FrameCounter == pc + 1U);
        assert(g_can2_pitch_rx_id == 0x26U);
        near(DM4310_Pitch.realangle, 0.8f, 0.001f);
        dm_fb(0x02U, PITCH_DM_P_MAX, 0.9f, 0.0f, frame);
        Can2Received_infoHandle(0x27U, frame);
        assert(DM4310_Pitch.feedback.FrameCounter == pc + 1U);
    }

    const uint32_t pitch_count = DM4310_Pitch.feedback.FrameCounter;
    const uint32_t dial_count = DM4310.feedback.FrameCounter;
    for (uint32_t length = 0U; length < 8U; ++length)
    {
        dm_fb((uint8_t)(GIMBAL_PITCH_MOTOR_ID & 0x0FU), PITCH_DM_P_MAX, 0.2f, 0.0f, frame);
        push_rx(&hfdcan2, FDCAN_RX_FIFO1, GIMBAL_PITCH_FEEDBACK_ID, frame);
        rxq[rxq_n - 1].length = length;
        dm_fb((uint8_t)(DIAL_MOTOR_ID & 0x0FU), DIAL_P_MAX, 0.2f, 0.0f, frame);
        push_rx(&hfdcan3, FDCAN_RX_FIFO1, DIAL_FEEDBACK_ID, frame);
        rxq[rxq_n - 1].length = length;
    }
    dm_fb((uint8_t)(GIMBAL_PITCH_MOTOR_ID & 0x0FU), PITCH_DM_P_MAX, 0.2f, 0.0f, frame);
    push_rx(&hfdcan2, FDCAN_RX_FIFO1, GIMBAL_PITCH_FEEDBACK_ID, frame);
    rxq[rxq_n - 1].type = FDCAN_REMOTE_FRAME;
    dm_fb((uint8_t)(DIAL_MOTOR_ID & 0x0FU), DIAL_P_MAX, 0.2f, 0.0f, frame);
    push_rx(&hfdcan3, FDCAN_RX_FIFO1, DIAL_FEEDBACK_ID, frame);
    rxq[rxq_n - 1].type = FDCAN_REMOTE_FRAME;
    HAL_FDCAN_RxFifo1Callback(&hfdcan2, FDCAN_IT_RX_FIFO1_NEW_MESSAGE);
    HAL_FDCAN_RxFifo1Callback(&hfdcan3, FDCAN_IT_RX_FIFO1_NEW_MESSAGE);
    assert(DM4310_Pitch.feedback.FrameCounter == pitch_count);
    assert(DM4310.feedback.FrameCounter == dial_count);

    dm_fb((uint8_t)(GIMBAL_PITCH_MOTOR_ID & 0x0FU), PITCH_DM_P_MAX, 0.2f, 0.0f, frame);
    push_rx(&hfdcan2, FDCAN_RX_FIFO1, GIMBAL_PITCH_FEEDBACK_ID, frame);
    dm_fb((uint8_t)(DIAL_MOTOR_ID & 0x0FU), DIAL_P_MAX, 0.2f, 0.0f, frame);
    push_rx(&hfdcan3, FDCAN_RX_FIFO1, DIAL_FEEDBACK_ID, frame);
    HAL_FDCAN_RxFifo1Callback(&hfdcan2, FDCAN_IT_RX_FIFO1_NEW_MESSAGE);
    HAL_FDCAN_RxFifo1Callback(&hfdcan3, FDCAN_IT_RX_FIFO1_NEW_MESSAGE);
    assert(DM4310_Pitch.feedback.FrameCounter == pitch_count + 1U);
    assert(DM4310.feedback.FrameCounter == dial_count + 1U);

    for (uint32_t bus = 0; bus < CAN_COUNT; ++bus)
    {
        assert(Send_Data(CAN_Instance[bus].can, 0x108U, frame, 8U, 0U));
        assert(last_tx_header.Identifier == 0x108U);
        assert(last_tx_header.DataLength == FDCAN_DLC_BYTES_8);
        assert(last_tx_header.FDFormat == (bus == 2 ? FDCAN_FD_CAN : FDCAN_CLASSIC_CAN));
        assert(last_tx_header.BitRateSwitch == (bus == 2 ? FDCAN_BRS_ON : FDCAN_BRS_OFF));
    }
    tx_result = HAL_ERROR;
    assert(!Send_Data(&hfdcan3, 0x108U, frame, 8U, 0U));
    assert(!Send_Data(NULL, 0x108U, frame, 8U, 0U));
    assert(!Send_Data(&hfdcan3, 0x108U, frame, 9U, 0U));
    tx_result = HAL_OK;

    Safety_Update();
    CAN_TxFrame_t tx = {0};
    tx.id = DIAL_MOTOR_ID;
    tx.dlc = 8;
    tx_result = HAL_ERROR;
    for (unsigned i = 0; i < SAFETY_CAN_TX_FAIL_LIMIT; ++i)
    {
        xQueueSend(CAN_Instance[2].tx_queue, &tx, 0);
        CAN_Tx();
    }
    assert(last_tx_bus == &hfdcan3);
    assert(Safety_GetFaultDetail() & SAFETY_DETAIL_CAN3_TX);
    tx_result = HAL_OK;
    Safety_Init();
    Safety_Update();
    const int before_recovery_tx = tx_calls;
    xQueueSend(CAN_Instance[2].tx_queue, &tx, 0);
    bus_off[2] = 1;
    CAN_Tx();
    assert(tx_calls == before_recovery_tx && pending_queue == NULL);
    Safety_Update();
    assert(abort_calls == 1 && stop_calls == 1 && start_h3 == 2);
    assert(Safety_GetFaultDetail() & SAFETY_DETAIL_CAN3_BUSOFF);
    assert(!Safety_VehicleStopRequired());
    bus_off[2] = 0;
    CAN_Tx();
    Safety_Update();
    assert(Safety_IsLocked());
    printf("PASS: three-bus topology/dispatch, FD+BRS isolation, malformed RX rejection, bus-off latch\n");
    return 0;
}
