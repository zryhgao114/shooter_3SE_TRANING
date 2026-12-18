#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "system.h"
#include "statemachine.h"
#include "DM4310_pitch.h"
#include "DM4310.h"
#include "DM6006.h"
#include "DJI3508.h"

RC_Ctrl_t rc_ctrl;
CAN_Instance_t CAN_Instance[3];
static TickType_t tick;
static int queue_ok = 1;
static CAN_TxFrame_t sent_pitch;

TickType_t xTaskGetTickCount(void) { return tick; }
TickType_t xTaskGetTickCountFromISR(void) { return tick; }
void vTaskDelay(TickType_t value) { tick += value; }
void Remote_Get(RC_Ctrl_t *out) { *out = rc_ctrl; }
int xQueueSend(QueueHandle_t queue, const void *item, TickType_t wait)
{
    (void)queue; (void)wait;
    const CAN_TxFrame_t *frame = item;
    assert(frame->dlc == 8U && frame->is_extended == 0U);
    if (frame->id == GIMBAL_PITCH_MOTOR_ID) sent_pitch = *frame;
    return queue_ok;
}

static void near(float value, float expected, float tol)
{
    assert(isfinite(value) && fabsf(value - expected) <= tol);
}

static uint16_t raw(float value, float max, unsigned bits)
{
    return (uint16_t)lroundf((value + max) * ((1U << bits) - 1U) / (2.0f * max));
}

static void feedback(float position, float velocity, uint8_t status, uint8_t temp)
{
    const uint16_t p = raw(position, 12.5f, 16);
    const uint16_t v = raw(velocity, 30.0f, 12);
    uint8_t frame[8] = {(uint8_t)((status << 4) | 1U),
        (uint8_t)(p >> 8), (uint8_t)p, (uint8_t)(v >> 4),
        (uint8_t)((v & 15U) << 4), 0, temp, temp};
    DM4310_PitchReceive(frame);
}

static void initialize(void)
{
    memset(&rc_ctrl, 0, sizeof(rc_ctrl));
    for (int i = 0; i < 3; ++i) CAN_Instance[i].tx_queue = (void *)1;
    StateInit();
    DM4310_MotorInit(&DM4310);
    DM6006_MotorInit(&DM6006);
    DJIMotorInit();
    DM4310_PitchInit();
    Gymba_Init();
    Gymba_Release();
    Shoot_Init();
    Shoot_Block();
    queue_ok = 1;
}

static void calibrate(float zero)
{
    feedback(zero, 0.0f, 1U, 30U);
    g_pitch_dm.zero_request = 1U;
    Gymba_Run();
    assert(g_pitch_dm.calibrated);
    near(DM4310_Pitch.realangle, 0.0f, 0.0f);
}

static void test_pitch(void)
{
    initialize();
    state.gymba_pitch_speed = 2.0f;
    feedback(1.0f, 0.0f, 1U, 30U);
    Gymba_Rough();
    rc_ctrl.rc.ch1 = 660;
    for (int i = 0; i < 100; ++i) { ++tick; Gymba_Run(); }
    assert(!g_pitch_dm.calibrated);
    near(DM4310_Pitch.out, 0.0f, 0.0f);
    Gymba_Release();
    calibrate(1.0f);
    Gymba_Rough();
    for (int i = 0; i < 400; ++i)
    {
        ++tick; feedback(1.0f, 0.0f, 1U, 30U); Gymba_Run();
        assert(fabsf(DM4310_Pitch.out) <= 1.0f);
        assert((sent_pitch.data[3] & 15U) == 0 && sent_pitch.data[4] == 0);
        assert(sent_pitch.data[5] == 0 && (sent_pitch.data[6] & 0xF0U) == 0);
    }
    near(DM4310_Pitch.targetangle, 37.5f * 0.01745329252f, 0.00001f);
    assert(DM4310.targetangle == 0.0f);
    for (int i = 0; i < 20; ++i) { ++tick; Gymba_Run(); }
    assert(g_pitch_dm.feedback_lost && !g_pitch_dm.calibrated);
    assert(g_pitch_dm.fault == PITCH_FAULT_TIMEOUT && DM4310_Pitch.protect);
    near(g_pitch_adrc.u, 0.0f, 0.0f);
    assert(sent_pitch.data[7] == 0xFDU);
    ++tick; feedback(1.0f, 0.0f, 1U, 30U); Gymba_Run();
    assert(DM4310_Pitch.protect && !g_pitch_dm.calibrated);
    Gymba_Release();
    calibrate(1.0f);
    g_pitch_dm.reset_request = 1U; Gymba_Run();
    assert(!DM4310_Pitch.protect);
    Gymba_Rough();
    ++tick; feedback(1.8f, 0.0f, 1U, 30U); Gymba_Run();
    assert(g_pitch_dm.fault == PITCH_FAULT_LIMIT);
    near(DM4310_Pitch.out, 0.0f, 0.0f);
    ++tick; feedback(1.0f, 0.0f, 1U, 30U); Gymba_Run();
    assert(DM4310_Pitch.protect);
}

static void test_pitch_faults(void)
{
    initialize(); calibrate(12.4f);
    feedback(-12.4f, 0.0f, 1U, 30U); DM4310_PitchUpdate();
    near(DM4310_Pitch.realangle, 0.2f, 0.001f);
    DM4310_Pitch.dir = REVERSE;
    feedback(-12.4f, 0.0f, 1U, 30U); DM4310_PitchUpdate();
    near(DM4310_Pitch.realangle, -0.2f, 0.001f);
    DM4310_Pitch.dir = FORWARD;
    initialize(); calibrate(0.0f);
    DM4310_Pitch.targetangle = NAN;
    DM4310_PitchControl();
    assert(g_pitch_dm.fault == PITCH_FAULT_INVALID);
    initialize(); calibrate(0.0f);
    feedback(0.0f, 0.0f, 8U, 30U); DM4310_PitchUpdate();
    assert(g_pitch_dm.fault == PITCH_FAULT_MOTOR);
    initialize(); calibrate(0.0f);
    feedback(0.0f, 0.0f, 1U, 200U); DM4310_PitchUpdate();
    assert(g_pitch_dm.fault == PITCH_FAULT_MOTOR);
    initialize(); calibrate(0.0f);
    queue_ok = 0; DM4310_PitchSend((void *)1);
    assert(g_pitch_dm.fault == PITCH_FAULT_TX && g_pitch_dm.tx_dropped == 1U);
    queue_ok = 1;
    initialize(); calibrate(0.0f);
    for (int i = 0; i <= 50; ++i)
    {
        ++tick;
        if (i % 5 == 0) feedback(0.0f, 4.0f, 1U, 30U);
        DM4310_PitchUpdate(); DM4310_PitchControl();
        if (i < 50) assert(!DM4310_Pitch.protect);
    }
    assert(g_pitch_dm.fault == PITCH_FAULT_OVERSPEED);
}

static void test_firing(void)
{
    initialize();
    state.shoot_speed = PUSH_SHOOT_SPEED;
    Shoot_Push();
    const float speed = PUSH_SHOOT_SPEED * 6.283185307f / (60.0f * 19.0f);
    for (int i = 0; i < 3; ++i)
    {
        ++DJI3508[i].feedback.FrameCounter;
        DJI3508[i].realrotationrate = speed;
    }
    DJI3508[0].realrotationrate = -speed;
    ++DM4310.feedback.FrameCounter;
    Shoot_Run();
    assert(!g_shooter_state.firing && g_shooter_state.blocked);
    near(DM4310.targetangle, 0.0f, 0.0f);
    DJI3508[0].realrotationrate = speed;
    Shoot_Run();
    assert(g_shooter_state.firing && g_shooter_state.stir_steps == 1);
    near(DM4310.targetangle, 1.0471976f, 0.00001f);
    assert(DM4310.can_txframe.id == DIAL_MOTOR_ID);
    Shoot_Run();
    assert(g_shooter_state.stir_steps == 1);
    Shoot_Block(); Shoot_Run();
    near(DM4310.out, 0.0f, 0.0f);
    for (int i = 0; i < 3; ++i) near(DJI3508[i].out, 0.0f, 0.0f);
}

static void test_existing_protection(void)
{
    initialize();
    now.online = 1U; now.rc.s1 = RC_SW_DOWN; now.rc.s2 = RC_SW_DOWN;
    for (int i = 0; i <= 150; i += 5)
    {
        tick += 5U;
        DJI3508[0].out = 9000.0f;
        DJI3508[0].realrotationrate = 0.0f;
        ++DJI3508[0].feedback.FrameCounter;
        DJI3508_Judge();
        if (i < 150) assert(!DJI3508[0].protect);
    }
    assert(DJI3508[0].protect);
    DJI3508Release();
    for (int i = 0; i < 100; ++i)
    {
        tick += 5; ++DJI3508[0].feedback.FrameCounter; DJI3508_Judge();
    }
    assert(DJI3508[0].protect);
    now.rc.s1 = now.rc.s2 = RC_SW_UP;
    for (int i = 0; i <= 60; ++i)
    {
        tick += 5; ++DJI3508[0].feedback.FrameCounter; DJI3508_Judge();
    }
    assert(!DJI3508[0].protect);
    rc_ctrl.online = rc_ctrl.armed = 1U;
    rc_ctrl.rc.s1 = rc_ctrl.rc.s2 = RC_SW_DOWN;
    DM4310_Pitch.protect = 1U;
    StateUpdate();
    assert(state.rc_state == PROTECT && state.shoot_state == STOP);
}

int main(void)
{
    test_pitch();
    test_pitch_faults();
    test_firing();
    test_existing_protection();
    puts("PASS: pitch ADRC, zero gate, independent motors, MIT frames, limits, "
         "timeout/reconnect, latched faults, 5ms feedback timing, firing interlocks");
    return 0;
}
