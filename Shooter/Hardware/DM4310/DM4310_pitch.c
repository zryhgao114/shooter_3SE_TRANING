#include "DM4310_pitch.h"
#include "system.h"
#include <math.h>
#include <string.h>

motor_t DM4310_Pitch;
ADRC g_pitch_adrc;
PitchDMStatus_t g_pitch_dm;

/* ISR publishes only a mailbox; controller and zero offset belong to GymbaTask. */
static volatile uint8_t rx_data[8];
static volatile uint32_t rx_count;
static volatile TickType_t rx_tick;
static uint32_t consumed;
static TickType_t feedback_tick;
static TickType_t over_tick, stall_tick;
static uint8_t over_active, stall_active;

static float decode(uint16_t value, float max, uint8_t bits)
{
    return (float)value * (2.0f * max) / (float)((1U << bits) - 1U) - max;
}

static uint16_t encode(float value, float max, uint8_t bits)
{
    if (value > max) value = max;
    if (value < -max) value = -max;
    return (uint16_t)((value + max) * (float)((1U << bits) - 1U) / (2.0f * max));
}

static void fault(uint8_t reason)
{
    if (g_pitch_dm.fault == PITCH_FAULT_NONE) g_pitch_dm.fault = reason;
    DM4310_Pitch.protect = 1U;
}

static void pack_torque(float torque)
{
    CAN_TxFrame_t *frame = &DM4310_Pitch.can_txframe;
    const uint16_t p = encode(0.0f, PITCH_DM_P_MAX, 16);
    const uint16_t v = encode(0.0f, PITCH_DM_V_MAX, 12);
    const uint16_t t = encode(torque, PITCH_DM_T_MAX, 12);
    memset(frame, 0, sizeof(*frame));
    frame->id = GIMBAL_PITCH_MOTOR_ID;
    frame->dlc = 8U;
    frame->data[0] = (uint8_t)(p >> 8);
    frame->data[1] = (uint8_t)p;
    frame->data[2] = (uint8_t)(v >> 4);
    frame->data[3] = (uint8_t)((v & 0xFU) << 4);
    frame->data[6] = (uint8_t)(t >> 8);
    frame->data[7] = (uint8_t)t;
}

void DM4310_PitchRelease(void)
{
    DM4310_Pitch.targetangle = DM4310_Pitch.realangle;
    DM4310_Pitch.targetrotationrate = 0.0f;
    DM4310_Pitch.out = 0.0f;
    LADRCReset(&g_pitch_adrc, DM4310_Pitch.realangle, DM4310_Pitch.realrotationrate);
    over_active = stall_active = 0U;
    pack_torque(0.0f);
}

void DM4310_PitchInit(void)
{
    memset(&DM4310_Pitch, 0, sizeof(DM4310_Pitch));
    memset(&g_pitch_dm, 0, sizeof(g_pitch_dm));
    g_pitch_dm.feedback_lost = 1U;
    rx_count = consumed = 0U;
    rx_tick = feedback_tick = 0U;
    DM4310_Pitch.type = MOTOR_DM4310;
    DM4310_Pitch.id = DM4310_Pitch.CAN_id = GIMBAL_PITCH_MOTOR_ID;
    DM4310_Pitch.dir = GIMBAL_PITCH_DIRECTION > 0 ? FORWARD : REVERSE;
    DM4310_Pitch.mode = MODE_MIT;
    DM4310_Pitch.Reductionratio = (uint8_t)GIMBAL_PITCH_GEAR_RATIO;
    LADRCInitialize(&g_pitch_adrc, GYMBA_PERIOD_S, PITCH_DM_ADRC_R,
                    PITCH_DM_ADRC_WC, PITCH_DM_ADRC_WO, PITCH_DM_ADRC_B,
                    PITCH_DM_ADRC_Z3_LIMIT, PITCH_DM_TORQUE_LIMIT, 0.0f, 0.0f);
    DM4310_PitchRelease();
}

void DM4310_PitchReceive(const uint8_t data[8])
{
    if (data == NULL || (data[0] & 0xFU) != GIMBAL_PITCH_MOTOR_ID) return;
    for (unsigned i = 0; i < 8U; ++i) rx_data[i] = data[i];
    rx_tick = xTaskGetTickCountFromISR();
    ++rx_count;
}

static uint8_t safe_to_reset(void)
{
    return !g_gymba_state.active && (state.rc_state == LOCKED || state.rc_state == PROTECT) &&
           state.shoot_state == STOP &&
           !g_pitch_dm.feedback_lost && g_pitch_dm.motor_state <= 1U &&
           DM4310_Pitch.feedback.Temperature < PITCH_DM_TEMP_LIMIT &&
           fabsf(DM4310_Pitch.realrotationrate) < 0.1f;
}

void DM4310_PitchUpdate(void)
{
    uint8_t data[8];
    uint32_t count;
    TickType_t received;
    taskENTER_CRITICAL();
    count = rx_count;
    received = rx_tick;
    for (unsigned i = 0; i < 8U; ++i) data[i] = rx_data[i];
    taskEXIT_CRITICAL();

    if (count != consumed)
    {
        consumed = count;
        feedback_tick = received;
        const uint16_t p = (uint16_t)((data[1] << 8) | data[2]);
        const uint16_t v = (uint16_t)((data[3] << 4) | (data[4] >> 4));
        g_pitch_dm.raw_position = decode(p, PITCH_DM_P_MAX, 16);
        g_pitch_dm.motor_state = data[0] >> 4;
        DM4310_Pitch.error_id = g_pitch_dm.motor_state;
        DM4310_Pitch.feedback.Temperature = data[6] > data[7] ? data[6] : data[7];
        DM4310_Pitch.realrotationrate = decode(v, PITCH_DM_V_MAX, 12) *
                                       (float)DM4310_Pitch.dir / GIMBAL_PITCH_GEAR_RATIO;
        float delta = g_pitch_dm.raw_position - g_pitch_dm.zero_position;
        /* MIT position wraps at +/-PMAX, not at +/-pi. */
        if (delta > PITCH_DM_P_MAX) delta -= 2.0f * PITCH_DM_P_MAX;
        if (delta < -PITCH_DM_P_MAX) delta += 2.0f * PITCH_DM_P_MAX;
        DM4310_Pitch.realangle = delta * (float)DM4310_Pitch.dir / GIMBAL_PITCH_GEAR_RATIO;
        DM4310_Pitch.feedback.FrameCounter = count;
        if (g_pitch_dm.motor_state > 1U ||
            DM4310_Pitch.feedback.Temperature >= PITCH_DM_TEMP_LIMIT)
            fault(PITCH_FAULT_MOTOR);
    }
    g_pitch_dm.feedback_lost = consumed == 0U ||
        (TickType_t)(xTaskGetTickCount() - feedback_tick) >= pdMS_TO_TICKS(GYMBA_FB_TIMEOUT_MS);
    if (g_pitch_dm.feedback_lost && g_pitch_dm.calibrated)
    {
        g_pitch_dm.calibrated = 0U;
        fault(PITCH_FAULT_TIMEOUT);
    }
    if (g_pitch_dm.calibrated && !g_pitch_dm.feedback_lost &&
        (DM4310_Pitch.realangle < (GYMBA_PITCH_MIN_DEG - GYMBA_PITCH_TRIP_MARGIN_DEG) * 0.01745329252f ||
         DM4310_Pitch.realangle > (GYMBA_PITCH_MAX_DEG + GYMBA_PITCH_TRIP_MARGIN_DEG) * 0.01745329252f))
        fault(PITCH_FAULT_LIMIT);
    if (g_pitch_dm.zero_request)
    {
        g_pitch_dm.zero_request = 0U;
        if (safe_to_reset())
        {
            g_pitch_dm.zero_position = g_pitch_dm.raw_position;
            g_pitch_dm.calibrated = 1U;
            DM4310_Pitch.realangle = 0.0f;
            DM4310_PitchRelease();
        }
    }
    if (g_pitch_dm.reset_request)
    {
        g_pitch_dm.reset_request = 0U;
        if (safe_to_reset() && g_pitch_dm.calibrated &&
            DM4310_Pitch.realangle >= GYMBA_PITCH_MIN_DEG * 0.01745329252f &&
            DM4310_Pitch.realangle <= GYMBA_PITCH_MAX_DEG * 0.01745329252f)
        {
            g_pitch_dm.fault = PITCH_FAULT_NONE;
            DM4310_Pitch.protect = 0U;
            DM4310_PitchRelease();
        }
    }
}

static uint8_t sustained(uint8_t condition, uint8_t *active, TickType_t *start,
                         uint32_t duration)
{
    if (!condition) { *active = 0U; return 0U; }
    if (!*active) { *active = 1U; *start = xTaskGetTickCount(); }
    return (TickType_t)(xTaskGetTickCount() - *start) >= pdMS_TO_TICKS(duration);
}

void DM4310_PitchControl(void)
{
    motor_t *mot = &DM4310_Pitch;
    if (g_pitch_dm.feedback_lost || !g_pitch_dm.calibrated || mot->protect ||
        g_pitch_dm.motor_state != 1U)
    {
        DM4310_PitchRelease();
        return;
    }
    const float min = GYMBA_PITCH_MIN_DEG * 0.01745329252f;
    const float max = GYMBA_PITCH_MAX_DEG * 0.01745329252f;
    const float margin = GYMBA_PITCH_TRIP_MARGIN_DEG * 0.01745329252f;
    if (!isfinite(mot->targetangle) || !isfinite(mot->realangle) ||
        !isfinite(mot->realrotationrate))
        fault(PITCH_FAULT_INVALID);
    else if (mot->realangle < min - margin || mot->realangle > max + margin)
        fault(PITCH_FAULT_LIMIT);
    else
    {
        if (mot->targetangle < min) mot->targetangle = min;
        if (mot->targetangle > max) mot->targetangle = max;
        float torque = LADRCUpdate(&g_pitch_adrc, mot->targetangle, mot->realangle,
                                   mot->realrotationrate, 0.0f);
        /* At a travel boundary, the observer must not compensate with outward torque. */
        if ((mot->realangle <= min && torque < 0.0f) ||
            (mot->realangle >= max && torque > 0.0f)) torque = 0.0f;
        g_pitch_adrc.u = torque;
        mot->out = torque;
        if (sustained(fabsf(mot->realrotationrate) >= PITCH_DM_SPEED_LIMIT,
                      &over_active, &over_tick, PITCH_DM_OVER_MS))
            fault(PITCH_FAULT_OVERSPEED);
        if (sustained(fabsf(mot->targetangle - mot->realangle) >= 0.30f &&
                      fabsf(mot->realrotationrate) <= 0.10f &&
                      fabsf(torque) >= PITCH_DM_TORQUE_LIMIT * 0.85f,
                      &stall_active, &stall_tick, PITCH_DM_STALL_MS))
            fault(PITCH_FAULT_STALL);
        if (!mot->protect)
        {
            pack_torque(torque * (float)mot->dir);
            return;
        }
    }
    DM4310_PitchRelease();
}

void DM4310_PitchEnable(QueueHandle_t queue)
{
    if (queue == NULL || DM4310_Pitch.protect) return;
    CAN_TxFrame_t frame = {0};
    frame.id = GIMBAL_PITCH_MOTOR_ID;
    frame.dlc = 8U;
    memset(frame.data, 0xFF, 7);
    frame.data[7] = 0xFCU;
    if (xQueueSend(queue, &frame, 0U) != pdPASS) ++g_pitch_dm.tx_dropped;
}

void DM4310_PitchSend(QueueHandle_t queue)
{
    if (DM4310_Pitch.protect)
    {
        memset(DM4310_Pitch.can_txframe.data, 0xFF, 7);
        DM4310_Pitch.can_txframe.data[7] = 0xFDU;
    }
    if (queue == NULL || xQueueSend(queue, &DM4310_Pitch.can_txframe, 0U) != pdPASS)
    {
        ++g_pitch_dm.tx_dropped;
        fault(PITCH_FAULT_TX);
        DM4310_PitchRelease();
    }
}
