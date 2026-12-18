#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "system.h"
#include "adrc.h"
#include "DM6006.h"
#include "MG6012-i8.h"

system_state_t state;
RC_Ctrl_t rc_ctrl;
CAN_Instance_t CAN_Instance[3];
static TickType_t tick;
static unsigned int sends;

TickType_t xTaskGetTickCount(void) { return tick; }
void vTaskDelay(TickType_t ticks) { tick += ticks; }
void Remote_Get(RC_Ctrl_t *out) { *out = rc_ctrl; }
int xQueueSend(QueueHandle_t queue, const void *item, TickType_t ticks)
{
    (void)queue;
    (void)ticks;
    const CAN_TxFrame_t *frame = item;
    assert(frame->dlc == 8 && frame->is_extended == 0);
    ++sends;
    return 1;
}

static void near_value(float actual, float expected, float tolerance)
{
    assert(isfinite(actual));
    assert(fabsf(actual - expected) <= tolerance);
}

static void test_equations(void)
{
    ADRC adrc;
    LADRCInitialize(&adrc, 0.001f, 20.0f, 6.0f, 22.0f,
                     40.0f, 10000.0f, 20.0f, 0.0f, 0.0f);
    LADRCReset(&adrc, 0.0f, 0.0f);
    adrc.eso.z1 = 0.1f;
    adrc.eso.z2 = 0.2f;
    adrc.eso.z3 = 0.3f;
    adrc.u = 0.4f;
    /* Forward Euler LESO equations, evaluated from the previous state. */
    near_value(LADRCUpdate(&adrc, 1.0f, 0.0f, 0.5f, 0.25f),
               (36.0f * -0.0936f + 12.0f * -0.1f + 0.7648f) / 40.0f + 0.25f,
               0.00001f);
    near_value(adrc.ltd.x1, 0.0f, 0.000001f);
    near_value(adrc.ltd.x2, 0.4f, 0.000001f);
    near_value(adrc.eso.z1, 0.0936f, 0.000001f);
    near_value(adrc.eso.z2, 0.0711f, 0.000001f);
    near_value(adrc.eso.z3, -0.7648f, 0.000001f);
    near_value(LADRCUpdate(&adrc, NAN, 0.0f, 0.0f, 0.0f), 0.0f, 0.0f);
    near_value(adrc.u, 0.0f, 0.0f);
    adrc.eso.b = 0.0f;
    near_value(LADRCUpdate(&adrc, 1.0f, 0.0f, 0.0f, 0.0f), 0.0f, 0.0f);
    adrc.eso.b = 40.0f;
    adrc.eso.z3 = INFINITY;
    near_value(LADRCUpdate(&adrc, 0.0f, 0.0f, 0.0f, 0.0f), 0.0f, 0.0f);
}

static void test_plant(float b, float wc, float wo, float disturbance, float limit)
{
    ADRC adrc;
    LADRCInitialize(&adrc, 0.001f, 20.0f, wc, wo, b,
                     10000.0f, limit, 0.0f, 0.0f);
    if (b < 1.0f)
    {
        adrc.esf.k_2 = 8.0f;
        adrc.eso.beta_03 *= 0.30f;
    }
    float position = 0.0f;
    float velocity = 0.0f;
    for (int i = 0; i < 10000; ++i)
    {
        const float u = LADRCUpdate(&adrc, 0.3f, position, velocity, 0.0f);
        assert(isfinite(u) && fabsf(u) <= limit);
        const float acceleration = b * u + (i > 2000 ? disturbance : 0.0f);
        position += 0.001f * velocity;
        velocity += 0.001f * acceleration;
    }
    near_value(position, 0.3f, 0.005f);
    near_value(velocity, 0.0f, 0.005f);
    near_value(adrc.eso.z3, disturbance, 0.02f);
}

static void initialize(void)
{
    DM6006_MotorInit(&DM6006);
    MGMotorInit(&MG6012_i8);
    memset(&rc_ctrl, 0, sizeof(rc_ctrl));
    for (int i = 0; i < 3; ++i) CAN_Instance[i].tx_queue = (void *)1;
    Gymba_Init();
    state.gymba_yaw_angle_step = ROUGH_GYMBA_YAW_ANGLE_STEP;
    state.gymba_pitch_angle_step = ROUGH_GYMBA_PITCH_ANGLE_STEP;
}

static void run_tick(int yaw_feedback, int pitch_feedback)
{
    ++tick;
    if (yaw_feedback) ++DM6006.feedback.FrameCounter;
    if (pitch_feedback) ++MG6012_i8.feedback.FrameCounter;
    Gymba_Run();
    assert(isfinite(DM6006.out) && fabsf(DM6006.out) <= 2000.0f);
    assert(isfinite(MG6012_i8.out) && fabsf(MG6012_i8.out) <= 900.0f);
    assert(DM6006.can_txframe.id == 0x07 && MG6012_i8.can_txframe.id == 0x141);
    assert((DM6006.can_txframe.data[3] & 0x0F) == 0);
    assert(DM6006.can_txframe.data[4] == 0 && DM6006.can_txframe.data[5] == 0);
    assert((DM6006.can_txframe.data[6] & 0xF0) == 0);
    assert(MG6012_i8.can_txframe.data[0] == 0xA1);
    const int16_t iq = (int16_t)((uint16_t)MG6012_i8.can_txframe.data[4] |
                                 ((uint16_t)MG6012_i8.can_txframe.data[5] << 8));
    near_value(MG6012_i8.out, (float)iq, 0.0f);
}

static void test_state_machine(void)
{
    initialize();
    Gymba_Release();
    run_tick(1, 1);
    near_value(DM6006.out, 0.0f, 0.0f);
    near_value(MG6012_i8.out, 0.0f, 0.0f);
    Gymba_Rough();
    run_tick(1, 1);
    near_value(DM6006.out, 0.0f, 0.0f);
    near_value(MG6012_i8.out, 0.0f, 0.0f);
    rc_ctrl.rc.ch2 = -660;
    rc_ctrl.rc.ch1 = 660;
    for (int i = 0; i < 350; ++i) run_tick(1, 1);
    assert(DM6006.targetangle > 1.0f);
    near_value(MG6012_i8.targetangle, GYMBA_PITCH_MAX_DEG * MG6012_DEG2RAD, 0.00001f);
    rc_ctrl.rc.ch1 = -660;
    for (int i = 0; i < 500; ++i) run_tick(1, 1);
    assert(g_gymba_state.yaw_stall == 1);
    near_value(DM6006.out, 0.0f, 0.0f);
    near_value(MG6012_i8.targetangle, GYMBA_PITCH_MIN_DEG * MG6012_DEG2RAD, 0.00001f);
    rc_ctrl.rc.ch2 = 660;
    run_tick(1, 1);
    assert(g_gymba_state.yaw_stall == 0);
    rc_ctrl.rc.ch2 = 0;
    for (int i = 0; i < 25; ++i) run_tick(0, 0);
    assert(g_gymba_state.yaw_fb_lost && g_gymba_state.pitch_fb_lost);
    near_value(DM6006.out, 0.0f, 0.0f);
    near_value(MG6012_i8.out, 0.0f, 0.0f);
    assert(g_yaw_adrc.u == 0.0f && g_pitch_adrc.u == 0.0f);
    rc_ctrl.rc.ch1 = 0;
    run_tick(1, 1);
    near_value(DM6006.out, 0.0f, 0.0f);
    near_value(MG6012_i8.out, 0.0f, 0.0f);
    MG6012_i8.realangle = (GYMBA_PITCH_MAX_DEG + 3.0f) * MG6012_DEG2RAD;
    run_tick(1, 1);
    assert(g_gymba_state.pitch_trip == 1 && g_gymba_state.pitch_trip_count == 1);
    near_value(MG6012_i8.out, 0.0f, 0.0f);
    run_tick(1, 1);
    assert(g_gymba_state.pitch_trip_count == 1);
    MG6012_i8.realangle = 0.0f;
    run_tick(1, 1);
    assert(g_gymba_state.pitch_trip == 0);
    Gymba_Fine();
    run_tick(1, 1);
    Gymba_Release();
    near_value(g_yaw_adrc.u, 0.0f, 0.0f);
    near_value(g_pitch_adrc.u, 0.0f, 0.0f);
    assert(sends > 0);
}

static void test_driver_boundaries(void)
{
    initialize();
    DM6006.realangle = 3.13f;
    DM6006.targetangle = -3.13f + 10.0f * DM6006_TWO_PI;
    for (int i = 0; i < 100; ++i) DM6006Control();
#if GYMBA_YAW_USE_ADRC
    assert(fabsf(g_yaw_adrc.esf.e_1) < 0.1f);
    assert(g_yaw_adrc.ltd.x2 > 0.0f);
    near_value(g_yaw_adrc.u, DM6006.out * 0.01f, 0.01f);
#endif
    DM6006Release();
    MG6012_i8Release();
    for (int i = 0; i < 3; ++i)
    {
        DM6006.targetangle = DM6006.realangle;
        DM6006Control();
        DM6006Release();
        near_value(g_yaw_adrc.u, 0.0f, 0.0f);
    }
    DM6006.targetangle = NAN;
    DM6006Control();
    near_value(DM6006.out, 0.0f, 0.0f);
    MG6012_i8.realrotationrate = INFINITY;
    MG6012_i8Control();
    near_value(MG6012_i8.out, 0.0f, 0.0f);
    MG6012_i8.realrotationrate = 0.0f;
    MG6012_i8.targetangle = 0.6f;
    MG6012_i8.realangle = 0.6f;
    uint8_t frame[8] = {0xA1, 0, 0, 0, 0, 0, 0x40, 0x40};
    MG6012_i8Motor_ParaHandle(&MG6012_i8, frame);
    MG6012_i8SetZero();
    near_value(MG6012_i8.realangle, 0.0f, 0.0f);
    near_value(MG6012_i8.targetangle, 0.0f, 0.0f);
    near_value(g_pitch_adrc.u, 0.0f, 0.0f);
    MG6012_i8.dir = REVERSE;
    MG6012_i8.targetangle = 0.5f;
    for (int i = 0; i < 100; ++i) MG6012_i8Control();
    assert(MG6012_i8.out < 0.0f);
#if GYMBA_PITCH_USE_ADRC
    near_value(g_pitch_adrc.u, -MG6012_i8.out, 0.0f);
#endif
}

int main(void)
{
    test_equations();
    test_plant(40.0f, 6.0f, 22.0f, 2.0f, 20.0f);
    test_plant(GYMBA_PITCH_ADRC_B, GYMBA_PITCH_ADRC_WC, GYMBA_PITCH_ADRC_WO,
               -5.0f, 900.0f);
    test_state_machine();
    test_driver_boundaries();
    printf("PASS yaw_adrc=%d pitch_adrc=%d: equations, disturbance rejection, "
           "CAN, release/re-entry, timeout, limits, stall, wrap, zero, invalid data\n",
           GYMBA_YAW_USE_ADRC, GYMBA_PITCH_USE_ADRC);
    return 0;
}
