#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdint.h>

#include "system.h"
#include "statemachine.h"
#include "motor_init.h"
#include "DM4310_pitch.h"
#include "DM4310.h"
#include "DM6006.h"
#include "DJI3508.h"

/* ---------------- stubs / captured CAN frames ---------------- */
RC_Ctrl_t rc_ctrl;
CAN_Instance_t CAN_Instance[CAN_COUNT];
static TickType_t tick;

typedef struct { QueueHandle_t q; CAN_TxFrame_t frame; } LoggedFrame;
static LoggedFrame log_frames[512];
static int log_n;

TickType_t xTaskGetTickCount(void) { return tick; }
TickType_t xTaskGetTickCountFromISR(void) { return tick; }
void vTaskDelay(TickType_t value) { tick += value; }
void Remote_Get(RC_Ctrl_t *out) { *out = rc_ctrl; }

BaseType_t xQueueSend(QueueHandle_t queue, const void *item, TickType_t wait)
{
    (void)wait;
    const CAN_TxFrame_t *f = item;
    assert(f->dlc == 8U && f->is_extended == 0U);
    if (log_n < (int)(sizeof(log_frames) / sizeof(log_frames[0])))
    {
        log_frames[log_n].q = queue;
        log_frames[log_n].frame = *f;
        ++log_n;
    }
    return pdPASS;
}

static void clear_log(void) { log_n = 0; }

static const CAN_TxFrame_t *last_frame(QueueHandle_t q, uint32_t id)
{
    for (int i = log_n - 1; i >= 0; --i)
    {
        if (log_frames[i].q == q && log_frames[i].frame.id == id)
        {
            return &log_frames[i].frame;
        }
    }
    return NULL;
}

static int count_frames(QueueHandle_t q, uint32_t id)
{
    int n = 0;
    for (int i = 0; i < log_n; ++i)
    {
        if (log_frames[i].q == q && log_frames[i].frame.id == id) ++n;
    }
    return n;
}

/* ---------------- helpers ---------------- */
static void near_check(float value, float expected, float tol, int line)
{
    if (!(isfinite(value) && fabsf(value - expected) <= tol))
    {
        fprintf(stderr, "MISMATCH line %d: got %.6f expected %.6f tol %.6f\n",
                line, value, expected, tol);
        assert(0);
    }
}
#define near(v, e, t) near_check((v), (e), (t), __LINE__)

static uint16_t f2u(float x, float mn, float mx, unsigned bits)
{
    if (x < mn) x = mn;
    if (x > mx) x = mx;
    return (uint16_t)lroundf((x - mn) * ((float)((1U << bits) - 1U)) / (mx - mn));
}

static float u2f(uint16_t raw, float mn, float mx, unsigned bits)
{
    return (float)raw * (mx - mn) / (float)((1U << bits) - 1U) + mn;
}

static void dm_frame(uint8_t id, float pos, float vel, float tor,
                     uint8_t err, uint8_t temp, uint8_t out[8])
{
    const uint16_t p = f2u(pos, -12.5f, 12.5f, 16);
    const uint16_t v = f2u(vel, -30.0f, 30.0f, 12);
    const uint16_t t = f2u(tor, -10.0f, 10.0f, 12);
    out[0] = (uint8_t)((err << 4) | (id & 0x0FU));
    out[1] = (uint8_t)(p >> 8);
    out[2] = (uint8_t)p;
    out[3] = (uint8_t)((v >> 4) & 0xFFU);
    out[4] = (uint8_t)(((v & 0x0FU) << 4) | ((t >> 8) & 0x0FU));
    out[5] = (uint8_t)(t & 0xFFU);
    out[6] = temp;
    out[7] = temp;
}

/* yaw (DM6006) feedback: ±12.5 rad, ±45 rad/s, ±20 N*m, id 0x07 */
static void yaw_frame(float pos, float vel)
{
    const uint16_t p = f2u(pos, -12.5f, 12.5f, 16);
    const uint16_t v = f2u(vel, -45.0f, 45.0f, 12);
    uint8_t f[8] = {0x07U, (uint8_t)(p >> 8), (uint8_t)p, (uint8_t)(v >> 4),
                    (uint8_t)((v & 0x0FU) << 4), 0, 25, 25};
    DM6006Motor_ParaHandle(&DM6006, f);
}

/* pitch (DM4310 on CAN1): id nibble 1 */
static void pitch_frame(float pos, float vel)
{
    uint8_t f[8];
    dm_frame(0x01U, pos, vel, 0.0f, 0U, 30U, f);
    DM4310_PitchParaHandle(&DM4310_Pitch, f);
}

/* dial (DM4310 on CAN2): id nibble 8 */
static void dial_frame(float pos, float vel)
{
    uint8_t f[8];
    dm_frame(0x08U, pos, vel, 0.0f, 0U, 30U, f);
    DM4310Motor_ParaHandle(&DM4310, f);
}

/* DJI3508 feedback: big-endian angle | rpm | current | temp */
static void wheel_frame(int i, int16_t rpm)
{
    uint8_t f[8] = {0, 0, (uint8_t)((uint16_t)rpm >> 8), (uint8_t)(rpm & 0xFF), 0, 0, 30, 0};
    DJI3508Motor_ParaHandle(&DJI3508[i], f);
}

static QueueHandle_t q_can1(void) { return CAN_Instance[SYSTEM_CAN1_INDEX].tx_queue; }
static QueueHandle_t q_can2(void) { return CAN_Instance[SYSTEM_CAN2_INDEX].tx_queue; }

static void reset_all(void)
{
    memset(&rc_ctrl, 0, sizeof(rc_ctrl));
    for (uint32_t i = 0; i < CAN_COUNT; ++i)
    {
        CAN_Instance[i].tx_queue = (QueueHandle_t)(uintptr_t)(i + 1U);
        CAN_Instance[i].can = NULL;
    }
    tick = 0;
    clear_log();
    StateInit();
    MotorInit();
    Gymba_Init();
    Shoot_Init();
    Shoot_Block();
    Gymba_Release();
    clear_log();
}

static void rc_drive(uint8_t s1, uint8_t s2)
{
    rc_ctrl.online = 1U;
    rc_ctrl.armed = 1U;
    rc_ctrl.protect = 0U;
    rc_ctrl.rc.s1 = s1;
    rc_ctrl.rc.s2 = s2;
}

/* ============================================================
 * 1. CAN topology: enable frames go to the right bus
 * ============================================================ */
static void test_enable_frame_topology(void)
{
    reset_all();
    clear_log();
    Gymba_Init();
    Shoot_Init();
    const CAN_TxFrame_t *pitch_en = last_frame(q_can1(), GIMBAL_PITCH_MOTOR_ID);
    const CAN_TxFrame_t *yaw_en = last_frame(q_can2(), GIMBAL_YAW_MOTOR_ID);
    const CAN_TxFrame_t *dial_en = last_frame(q_can2(), DIAL_MOTOR_ID);
    assert(pitch_en != NULL && yaw_en != NULL && dial_en != NULL);
    for (int i = 0; i < 7; ++i)
    {
        assert(pitch_en->data[i] == 0xFFU && yaw_en->data[i] == 0xFFU);
    }
    assert(pitch_en->data[7] == 0xFCU && yaw_en->data[7] == 0xFCU);
    /* pitch enable must never go out on CAN2 and dial/yaw never on CAN1 */
    assert(last_frame(q_can2(), GIMBAL_PITCH_MOTOR_ID) == NULL);
    assert(last_frame(q_can1(), GIMBAL_YAW_MOTOR_ID) == NULL);
    assert(last_frame(q_can1(), DIAL_MOTOR_ID) == NULL);
}

/* ============================================================
 * 2. DM4310 pitch protocol position / direction
 * ============================================================ */
static void test_pitch_decode_and_direction(void)
{
    reset_all();

    pitch_frame(1.0f, 2.0f);
    assert(DM4310_Pitch.feedback.FrameCounter == 1U);
    near(DM4310_Pitch.realangle, 1.0f, 0.001f);
    near(DM4310_Pitch.realrotationrate, 2.0f, 0.02f);

    /* wrong motor id nibble must be ignored */
    uint8_t bad[8];
    dm_frame(0x02U, 1.0f, 2.0f, 0.0f, 0U, 30U, bad);
    DM4310_PitchParaHandle(&DM4310_Pitch, bad);
    assert(DM4310_Pitch.feedback.FrameCounter == 1U);

    DM4310_PitchRelease();
    near(DM4310_Pitch.realangle, 1.0f, 0.001f);
    near(DM4310_Pitch.targetangle, DM4310_Pitch.realangle, 0.0f);

    pitch_frame(1.2f, 0.0f);
    near(DM4310_Pitch.realangle, 1.2f, 0.001f);
    DM4310_PitchRelease();
    pitch_frame(1.4f, 0.0f);
    near(DM4310_Pitch.realangle, 1.4f, 0.001f);

    /* direction reversal applies directly to protocol feedback */
    DM4310_Pitch.dir = REVERSE;
    pitch_frame(2.0f, 3.0f);
    near(DM4310_Pitch.realangle, -2.0f, 0.001f);
    near(DM4310_Pitch.realrotationrate, -3.0f, 0.03f);
    DM4310_Pitch.dir = FORWARD;
    DM4310_PitchInit();
    pitch_frame(-0.2f, 0.0f);
    near(DM4310_Pitch.realangle, -0.2f, 0.001f);
}

/* ============================================================
 * 3. DM4310 pitch PID -> MIT frame pack
 * ============================================================ */
static float unpack_pos(const CAN_TxFrame_t *f)
{
    uint16_t p = (uint16_t)(((uint16_t)f->data[0] << 8) | f->data[1]);
    return u2f(p, PITCH_DM_P_MIN, PITCH_DM_P_MAX, 16);
}

static float unpack_vel(const CAN_TxFrame_t *f)
{
    uint16_t v = (uint16_t)(((uint16_t)f->data[2] << 4) | (f->data[3] >> 4));
    return u2f(v, PITCH_DM_V_MIN, PITCH_DM_V_MAX, 12);
}

static float unpack_tor(const CAN_TxFrame_t *f)
{
    uint16_t t = (uint16_t)(((uint16_t)(f->data[6] & 0x0FU) << 8) | f->data[7]);
    return u2f(t, PITCH_DM_T_MIN, PITCH_DM_T_MAX, 12);
}

static void test_pitch_control_frame(void)
{
    reset_all();
    pitch_frame(0.0f, 0.0f);
    /* zero quantized feedback error so PID math below is exact */
    DM4310_Pitch.realangle = 0.0f;
    DM4310_Pitch.realrotationrate = 0.0f;

    DM4310_Pitch.targetangle = 0.1f;
    DM4310_PitchControl();

    const CAN_TxFrame_t *f = &DM4310_Pitch.can_txframe;
    assert(f->id == GIMBAL_PITCH_MOTOR_ID && f->id == 0x01U);
    assert(f->dlc == 8U && f->is_extended == 0U);

    /* kp = kd = 0 in the MIT frame (closed loop is in this firmware) */
    assert((f->data[3] & 0x0FU) == 0U && f->data[4] == 0U);
    assert(f->data[5] == 0U && (f->data[6] & 0xF0U) == 0U);

    /* pos kp 6 * 0.1 = 0.6 rad/s ; speed kp 1 * 0.6 + ki 0.1 * 0.6 = 0.66 N*m */
    near(unpack_pos(f), 0.1f, 0.001f);
    near(unpack_vel(f), 0.6f, 0.02f);
    near(unpack_tor(f), 0.66f, 0.01f);
    assert(abs((int)DM4310_Pitch.out - 66) <= 1);  /* float rounding */

    /* large step: position loop output clamped to 3 rad/s, torque clamped to 1 N*m */
    DM4310_Pitch.targetangle = 2.0f;
    DM4310_PitchControl();
    near(unpack_vel(f), GIMBAL_PITCH_POS_OUT_MAX, 0.02f);
    near(unpack_tor(f), GIMBAL_PITCH_SPEED_OUT_MAX, 0.01f);

    /* release: zero torque frame and target anchored to measured */
    DM4310_PitchRelease();
    near(unpack_tor(f), 0.0f, 0.006f);     /* 12-bit quantization step 0.005 N*m */
    near(unpack_vel(f), 0.0f, 0.008f);     /* 12-bit quantization step 0.015 rad/s */
    near(DM4310_Pitch.targetangle, DM4310_Pitch.realangle, 1e-6f);
    assert(DM4310_Pitch.out == 0);

    /* wrap: real = 3.0 rad, target = -3.0 -> error wraps to +0.283 rad */
    reset_all();
    pitch_frame(0.0f, 0.0f);
    pitch_frame(3.0f, 0.0f);
    DM4310_Pitch.targetangle = -3.0f;
    DM4310_PitchControl();
    const float wrap_err = -6.0f + 2.0f * PITCH_DM_PI;
    near(unpack_vel(f), 6.0f * wrap_err, 0.02f);
    near(unpack_pos(f), 3.0f + wrap_err, 0.001f);
}

/* ============================================================
 * 4. Top-level state machine (main 12.16 semantics)
 * ============================================================ */
static void test_top_state_machine(void)
{
    reset_all();

    /* offline -> LOCKED */
    rc_drive(RC_SW_UP, RC_SW_DOWN);
    rc_ctrl.online = 0U;
    StateUpdate();
    assert(state.rc_state == LOCKED && state.shoot_state == STOP);

    /* online but not armed -> LOCKED */
    rc_drive(RC_SW_DOWN, RC_SW_DOWN);
    rc_ctrl.armed = 0U;
    StateUpdate();
    assert(state.rc_state == LOCKED && state.shoot_state == STOP);

    /* armed + s2 MID -> ROUGH + STOP + rough steps */
    rc_drive(RC_SW_DOWN, RC_SW_MID);
    StateUpdate();
    assert(state.rc_state == ROUGH && state.shoot_state == STOP);
    near(state.gymba_yaw_angle_step, ROUGH_GYMBA_YAW_ANGLE_STEP, 0.0f);
    near(state.gymba_pitch_angle_step, ROUGH_GYMBA_PITCH_ANGLE_STEP, 0.0f);
    near(state.gymba_yaw_angle_step, state.rough_yaw_angle_step, 1e-7f);
    near(state.gymba_pitch_angle_step, state.rough_pitch_angle_step, 1e-7f);

    /* s2 DOWN + s1 UP -> FINE + STOP */
    rc_drive(RC_SW_UP, RC_SW_DOWN);
    StateUpdate();
    assert(state.rc_state == FINE && state.shoot_state == STOP);
    near(state.gymba_yaw_angle_step, FINE_GYMBA_YAW_ANGLE_STEP, 0.0f);
    near(state.gymba_pitch_angle_step, FINE_GYMBA_PITCH_ANGLE_STEP, 0.0f);

    /* s1 MID -> READY 2000 rpm */
    rc_drive(RC_SW_MID, RC_SW_DOWN);
    StateUpdate();
    assert(state.rc_state == FINE && state.shoot_state == READY);
    near(state.shoot_speed, READY_SHOOT_SPEED, 0.0f);

    /* s1 DOWN -> PUSH 5000 rpm */
    rc_drive(RC_SW_DOWN, RC_SW_DOWN);
    StateUpdate();
    assert(state.rc_state == FINE && state.shoot_state == PUSH);
    near(state.shoot_speed, PUSH_SHOOT_SPEED, 0.0f);

    /* s2 MID while s1 DOWN -> ROUGH + STOP and outputs cleared */
    rc_drive(RC_SW_DOWN, RC_SW_MID);
    StateUpdate();
    assert(state.rc_state == ROUGH && state.shoot_state == STOP);
    near(state.shoot_speed, 0.0f, 0.0f);

    /* s2 UP -> LOCKED, all steps cleared */
    rc_drive(RC_SW_MID, RC_SW_UP);
    StateUpdate();
    assert(state.rc_state == LOCKED && state.shoot_state == STOP);
    near(state.gymba_yaw_angle_step, 0.0f, 0.0f);
    near(state.gymba_pitch_angle_step, 0.0f, 0.0f);
}

/* ============================================================
 * 5. Gimbal pitch limits / feedback trip / release on feedback loss
 * ============================================================ */
static void gymba_loop_step(float pitch_pos, float yaw_pos)
{
    ++tick;
    pitch_frame(pitch_pos, 0.0f);
    yaw_frame(yaw_pos, 0.0f);
    StateUpdate();
    if (state.rc_state == ROUGH) Gymba_Rough();
    else if (state.rc_state == FINE) Gymba_Fine();
    Gymba_Run();
}

static void test_pitch_limits_and_trip(void)
{
    reset_all();
    clear_log();
    pitch_frame(0.0f, 0.0f);
    yaw_frame(0.0f, 0.0f);
    DM4310_PitchRelease();
    rc_drive(RC_SW_UP, RC_SW_DOWN);   /* FINE */

    /* push pitch stick to full positive: target clamps to +37.5 deg */
    rc_ctrl.rc.ch1 = 660;
    for (int i = 0; i < 900; ++i)
    {
        gymba_loop_step(0.0f, 0.0f);
    }
    near(DM4310_Pitch.targetangle, 37.5f * 0.01745329252f, 0.002f);
    near(g_gymba_state.pitch_target_d, 37.5f, 0.1f);
    assert(g_gymba_state.pitch_trip == 0U);

    /* frame routing during run: pitch on CAN1, yaw on CAN2 */
    clear_log();
    gymba_loop_step(0.0f, 0.0f);
    assert(count_frames(q_can1(), GIMBAL_PITCH_MOTOR_ID) == 1);
    assert(count_frames(q_can2(), GIMBAL_YAW_MOTOR_ID) == 1);
    assert(count_frames(q_can2(), GIMBAL_PITCH_MOTOR_ID) == 0);

    /* push negative: target clamps to -15 deg */
    rc_ctrl.rc.ch1 = -660;
    for (int i = 0; i < 1100; ++i)
    {
        gymba_loop_step(0.0f, 0.0f);
    }
    near(DM4310_Pitch.targetangle, -15.0f * 0.01745329252f, 0.002f);
    near(g_gymba_state.pitch_target_d, -15.0f, 0.1f);

    /* feedback outside limit + 2 deg margin -> trip and release */
    rc_ctrl.rc.ch1 = 0;
    const float outside = (37.5f + 2.2f) * 0.01745329252f;
    ++tick;
    pitch_frame(outside, 0.0f);
    yaw_frame(0.0f, 0.0f);
    StateUpdate();
    Gymba_Fine();
    Gymba_Run();
    assert(g_gymba_state.pitch_trip == 1U);
    assert(DM4310_Pitch.out == 0);
    near(DM4310_Pitch.targetangle, outside, 0.002f);

    /* still outside: no control, remains tripped */
    ++tick;
    pitch_frame(outside, 0.0f);
    yaw_frame(0.0f, 0.0f);
    StateUpdate();
    Gymba_Fine();
    Gymba_Run();
    assert(g_gymba_state.pitch_trip == 1U);

    /* back inside exact range: trip clears and control resumes next cycle */
    ++tick;
    pitch_frame(0.5f, 0.0f);
    yaw_frame(0.0f, 0.0f);
    StateUpdate();
    Gymba_Fine();
    Gymba_Run();
    assert(g_gymba_state.pitch_trip == 0U);

    ++tick;
    pitch_frame(0.5f, 0.0f);
    yaw_frame(0.0f, 0.0f);
    StateUpdate();
    Gymba_Fine();
    Gymba_Run();
    assert(g_gymba_state.pitch_trip == 0U);

    /* feedback timeout > 20 ms: both axes flagged lost, pitch released */
    tick += 25;
    StateUpdate();
    Gymba_Fine();
    Gymba_Run();
    assert(g_gymba_state.pitch_fb_lost == 1U && g_gymba_state.yaw_fb_lost == 1U);
    assert(DM4310_Pitch.out == 0);
}

/* ============================================================
 * 6. Yaw stall latch / release (center or reverse push)
 * ============================================================ */
static void test_yaw_stall(void)
{
    reset_all();
    clear_log();
    pitch_frame(0.0f, 0.0f);
    yaw_frame(0.0f, 0.0f);
    rc_drive(RC_SW_DOWN, RC_SW_MID);   /* ROUGH: yaw step 0.004/ms */

    /* push yaw stick with frozen feedback: error grows until stall latches */
    rc_ctrl.rc.ch2 = 660;
    int latched_at = -1;
    for (int i = 0; i < 800; ++i)
    {
        gymba_loop_step(0.0f, 0.0f);
        if (g_gymba_state.yaw_stall == 1U)
        {
            latched_at = i;
            break;
        }
    }
    assert(latched_at > 0);
    assert(g_gymba_state.yaw_state == (uint8_t)YAW_ST_STALL);
    assert(g_gymba_state.yaw_stall_count == 1U);
    near(DM6006.targetangle, DM6006.realangle, 1e-6f);
    assert(DM6006.out == 0);

    /* still pushing forward does not release the latch */
    for (int i = 0; i < 50; ++i) gymba_loop_step(0.0f, 0.0f);
    assert(g_gymba_state.yaw_stall == 1U);

    /* center stick for 150 ms releases */
    rc_ctrl.rc.ch2 = 0;
    for (int i = 0; i < (int)(GYMBA_YAW_CENTER_MS - 2U); ++i)
    {
        gymba_loop_step(0.0f, 0.0f);
        assert(g_gymba_state.yaw_state == (uint8_t)YAW_ST_STALL);
    }
    for (int i = 0; i < 4; ++i) gymba_loop_step(0.0f, 0.0f);
    assert(g_gymba_state.yaw_stall == 0U);
    assert(g_gymba_state.yaw_state == (uint8_t)YAW_ST_POSITION);
    assert(g_gymba_state.yaw_stall_count == 1U);

    /* second stall (target now moves negative -> stall_dir = -1) */
    rc_ctrl.rc.ch2 = 660;
    int second = -1;
    for (int i = 0; i < 900; ++i)
    {
        gymba_loop_step(0.0f, 0.0f);
        if (g_gymba_state.yaw_stall == 1U && g_gymba_state.yaw_stall_count == 2U)
        {
            second = i;
            break;
        }
    }
    assert(second > 0);

    /* reverse push releases immediately */
    rc_ctrl.rc.ch2 = -660;
    gymba_loop_step(0.0f, 0.0f);
    assert(g_gymba_state.yaw_stall == 0U);
    assert(g_gymba_state.yaw_state == (uint8_t)YAW_ST_POSITION);
}

/* ============================================================
 * 7. Shoot state machine: ramp, fire interlock, stir steps, dir fault
 * ============================================================ */
static void shooter_loop(int16_t rpm0, int16_t rpm1, int16_t rpm2, float dial_pos)
{
    ++tick;
    wheel_frame(0, rpm0);
    wheel_frame(1, rpm1);
    wheel_frame(2, rpm2);
    dial_frame(dial_pos, 0.0f);
    Shoot_Run();
}

static void test_shooter(void)
{
    reset_all();
    clear_log();

    state.shoot_speed = PUSH_SHOOT_SPEED;
    Shoot_Push();
    assert(g_shooter_state.mode == 2U && g_shooter_state.active == 1U);
    const float target = (PUSH_SHOOT_SPEED / 60.0f) * 2.0f * 3.1415926535f / 19.0f;
    near(g_shooter_state.target_rad_s, target, 0.001f);

    /* 100 cycles with wheels standing still: ramp 20 rad/s^2 * 0.001 s = 0.02 per step */
    for (int i = 0; i < 100; ++i) shooter_loop(0, 0, 0, 0.0f);
    near(g_shooter_state.fric_cmd_rad_s, 2.0f, 0.021f);
    assert(g_shooter_state.firing == 0U && g_shooter_state.blocked == 1U);
    near(DM4310.targetangle, 0.0f, 0.0f);
    near((float)DJI3508[0].targetrotationrate, g_shooter_state.fric_cmd_rad_s, 1e-3f);

    /* routing: friction on CAN1 (0x200), dial on CAN2 (0x108) */
    clear_log();
    shooter_loop(0, 0, 0, 0.0f);
    assert(count_frames(q_can1(), SHOOTER_FRIC_TX_ID) == 1);
    assert(count_frames(q_can2(), DIAL_MOTOR_ID) == 1);
    assert(count_frames(q_can2(), SHOOTER_FRIC_TX_ID) == 0);
    assert(count_frames(q_can1(), DIAL_MOTOR_ID) == 0);

    /* wheels up to speed -> ready 95%, dial settled -> one 60 deg step */
    const int16_t rpm = (int16_t)PUSH_SHOOT_SPEED;
    shooter_loop(rpm, rpm, rpm, 0.0f);
    assert(g_shooter_state.firing == 1U && g_shooter_state.blocked == 0U);
    assert(g_shooter_state.stir_steps == 1U);
    near(DM4310.targetangle, SHOOT_STIR_STEP_RAD, 0.001f);

    /* dial not yet at target -> no second step */
    shooter_loop(rpm, rpm, rpm, 0.0f);
    assert(g_shooter_state.firing == 0U && g_shooter_state.stir_steps == 1U);

    /* dial reaches first step -> second step */
    shooter_loop(rpm, rpm, rpm, SHOOT_STIR_STEP_RAD);
    assert(g_shooter_state.firing == 1U && g_shooter_state.stir_steps == 2U);
    near(DM4310.targetangle, 2.0f * SHOOT_STIR_STEP_RAD, 0.001f);

    /* READY: wheels hold target, dial not fired */
    state.shoot_speed = READY_SHOOT_SPEED;
    Shoot_Ready();
    assert(g_shooter_state.mode == 1U);
    for (int i = 0; i < 5; ++i) shooter_loop(rpm, rpm, rpm, DM4310.targetangle);
    assert(g_shooter_state.firing == 0U && g_shooter_state.blocked == 0U);
    assert(g_shooter_state.stir_steps == 2U);

    /* STOP/BLOCK releases both friction and dial */
    Shoot_Block();
    shooter_loop(0, 0, 0, DM4310.targetangle);
    assert(g_shooter_state.mode == 0U && g_shooter_state.active == 0U);
    for (int i = 0; i < 3; ++i) near((float)DJI3508[i].out, 0.0f, 0.0f);
    near(DM4310.out, 0.0f, 0.0f);
    assert(DM4310.targetangle == DM4310.realangle);

    /* direction fault self-check: cmd > 2 rad/s but wheel 0 reports negative speed */
    state.shoot_speed = PUSH_SHOOT_SPEED;
    Shoot_Push();
    for (int i = 0; i < 230; ++i) shooter_loop(-500, 5000, 5000, 0.0f);
    assert((g_shooter_state.dir_fault_mask & 1U) == 1U);
    assert(g_shooter_state.fric_enabled == 0U);
    near((float)DJI3508[0].out, 0.0f, 0.0f);

    /* entering STOP/BLOCK clears the direction fault */
    Shoot_Block();
    assert(g_shooter_state.dir_fault_mask == 0U);
}

/* ============================================================
 * 8. Motor judges / auto-recover / Protect_Judge integration
 * ============================================================ */
static void test_judges(void)
{
    reset_all();
    clear_log();

    /* ---- DM4310_Pitch over-speed: threshold = POS_OUT_MAX * 1.5 = 4.5 rad/s ---- */
    DM4310_Pitch.targetangle = 0.0f;
    DM4310_Pitch.protect = 0U;
    for (int i = 0; i < 49; ++i)
    {
        pitch_frame(0.0f, 5.0f);
        DM4310_PitchJudge();
        assert(DM4310_Pitch.protect == 0U);
    }
    pitch_frame(0.0f, 5.0f);
    DM4310_PitchJudge();
    assert(DM4310_Pitch.protect == 1U);

    /* recover after 300 clean ms */
    for (int i = 0; i < 299; ++i)
    {
        pitch_frame(0.0f, 0.0f);
        DM4310_PitchJudge();
        assert(DM4310_Pitch.protect == 1U);
    }
    pitch_frame(0.0f, 0.0f);
    DM4310_PitchJudge();
    assert(DM4310_Pitch.protect == 0U);

    /* ---- DM4310_Pitch stall: err>=0.3 rad, speed<=0.3 rad/s, |out|>=85 ---- */
    DM4310_Pitch.targetangle = 1.0f;
    DM4310_Pitch.realangle = 0.0f;
    DM4310_Pitch.out = 100;
    for (int i = 0; i < 599; ++i)
    {
        pitch_frame(0.0f, 0.0f);
        DM4310_PitchJudge();
        assert(DM4310_Pitch.protect == 0U);
    }
    pitch_frame(0.0f, 0.0f);
    DM4310_PitchJudge();
    assert(DM4310_Pitch.protect == 1U);
    /* clear the condition, then recover 300 ms */
    DM4310_Pitch.targetangle = 0.0f;
    DM4310_Pitch.out = 0;
    for (int i = 0; i < 301; ++i)
    {
        pitch_frame(0.0f, 0.0f);
        DM4310_PitchJudge();
    }
    assert(DM4310_Pitch.protect == 0U);

    /* ---- DJI3508 stall: 150 ms, recover 300 ms ---- */
    DJI3508[0].out = 9000;
    DJI3508[0].protect = 0U;
    for (int i = 0; i < 149; ++i)
    {
        wheel_frame(0, 0);
        DJI3508_Judge();
        assert(DJI3508[0].protect == 0U);
    }
    wheel_frame(0, 0);
    DJI3508_Judge();
    assert(DJI3508[0].protect == 1U);
    /* early recovery requires absence of new stall: speed present resets stall count */
    for (int i = 0; i < 300; ++i)
    {
        wheel_frame(0, 3000);
        DJI3508_Judge();
        assert(DJI3508[0].protect == (i < 299) ? 1U : 0U);
    }

    /* ---- DM4310 dial stall: 200 ms, torque threshold 800 ---- */
    DM4310.targetangle = 1.0f;
    DM4310.realangle = 0.0f;
    DM4310.out = 900;
    DM4310.protect = 0U;
    for (int i = 0; i < 199; ++i)
    {
        dial_frame(0.0f, 0.0f);
        DM4310_Judge();
        assert(DM4310.protect == 0U);
    }
    dial_frame(0.0f, 0.0f);
    DM4310_Judge();
    assert(DM4310.protect == 1U);
    DM4310.targetangle = 0.0f;
    DM4310.out = 0;
    for (int i = 0; i < 301; ++i)
    {
        dial_frame(0.0f, 0.0f);
        DM4310_Judge();
    }
    assert(DM4310.protect == 0U);

    /* ---- DM6006 yaw over-speed: threshold = 10 * 1.5 = 15 rad/s ---- */
    DM6006.protect = 0U;
    for (int i = 0; i < 50; ++i)
    {
        yaw_frame(0.0f, 16.0f);
        DM6006_Judge();
    }
    assert(DM6006.protect == 1U);
    for (int i = 0; i < 301; ++i)
    {
        yaw_frame(0.0f, 0.0f);
        DM6006_Judge();
    }
    assert(DM6006.protect == 0U);

    /* ---- Protect_Judge integration: any motor protect -> PROTECT + STOP ---- */
    rc_drive(RC_SW_DOWN, RC_SW_DOWN);
    StateUpdate();
    assert(state.rc_state == FINE && state.shoot_state == PUSH);

    DM4310_Pitch.protect = 1U;
    StateUpdate();
    assert(state.rc_state == PROTECT && state.shoot_state == STOP);
    near(state.shoot_speed, 0.0f, 0.0f);
    near(state.gymba_yaw_angle_step, 0.0f, 0.0f);
    near(state.gymba_pitch_angle_step, 0.0f, 0.0f);
    DM4310_Pitch.protect = 0U;

    DM4310.protect = 1U;
    StateUpdate();
    assert(state.rc_state == PROTECT);
    DM4310.protect = 0U;

    DM6006.protect = 1U;
    StateUpdate();
    assert(state.rc_state == PROTECT);
    DM6006.protect = 0U;

    DJI3508[2].protect = 1U;
    StateUpdate();
    assert(state.rc_state == PROTECT);
    DJI3508[2].protect = 0U;

    StateUpdate();
    assert(state.rc_state == FINE && state.shoot_state == PUSH);
}

static void test_feedforward_settings_and_limits(void)
{
    reset_all();
    state.rough_yaw_feedforward = 0.3f;
    state.rough_pitch_feedforward = 0.1f;
    Gymba_Rough();
    near(DM6006.speedPID->forfeed, 0.3f, 0.0f);
    near(DM4310_Pitch.speedPID->forfeed, 0.1f, 0.0f);
    state.fine_yaw_feedforward = 0.15f;
    state.fine_pitch_feedforward = 0.05f;
    Gymba_Fine();
    near(DM6006.speedPID->forfeed, 0.15f, 0.0f);
    near(DM4310_Pitch.speedPID->forfeed, 0.05f, 0.0f);

    const float upper = GYMBA_PITCH_MAX_DEG * 0.0174533f;
    const float lower = GYMBA_PITCH_MIN_DEG * 0.0174533f;
    rc_drive(RC_SW_UP, RC_SW_DOWN);
    pitch_frame(upper, 0.0f);
    StateUpdate();
    Gymba_Release();
    Gymba_Fine();
    DM4310_Pitch.targetangle = upper;
    rc_ctrl.rc.ch1 = 660;
    Gymba_Run();
    near(DM4310_Pitch.speedPID->forfeed_param, 0.0f, 0.0f);
    rc_ctrl.rc.ch1 = -660;
    ++tick;
    pitch_frame(upper, 0.0f);
    Gymba_Run();
    near(DM4310_Pitch.speedPID->forfeed_param, -1.0f, 0.0f);

    pitch_frame(lower, 0.0f);
    DM4310_Pitch.targetangle = lower;
    Gymba_Run();
    near(DM4310_Pitch.speedPID->forfeed_param, 0.0f, 0.0f);
    rc_ctrl.rc.ch1 = 660;
    ++tick;
    pitch_frame(lower, 0.0f);
    Gymba_Run();
    near(DM4310_Pitch.speedPID->forfeed_param, 1.0f, 0.0f);
}

static void test_reverse_wheel_interlock(void)
{
    for (int wheel = 0; wheel < 3; ++wheel)
    {
        reset_all();
        state.shoot_speed = PUSH_SHOOT_SPEED;
        Shoot_Push();
        int16_t rpm[3] = {5000, 5000, 5000};
        rpm[wheel] = -5000;
        shooter_loop(rpm[0], rpm[1], rpm[2], 0.0f);
        assert(g_shooter_state.firing == 0U);
        assert(g_shooter_state.blocked == 1U);
        assert(g_shooter_state.stir_steps == 0U);
        assert(g_shooter_state.dir_fault_mask == 0U);
    }
}

static void test_no_yaw_feedback(void)
{
    reset_all();
    rc_drive(RC_SW_DOWN, RC_SW_DOWN);
    rc_ctrl.rc.ch1 = 100;
    for (int i = 0; i < 30; ++i)
    {
        ++tick;
        pitch_frame(0.0f, 0.0f);
        wheel_frame(0, 5000);
        wheel_frame(1, 5000);
        wheel_frame(2, 5000);
        dial_frame(0.0f, 0.0f);
        DM6006_Judge();
        StateUpdate();
        assert(state.rc_state == FINE && state.shoot_state == PUSH);
        Gymba_Fine();
        Shoot_Push();
        Gymba_Run();
        Shoot_Run();
    }
    assert(DM6006.feedback.FrameCounter == 0U && DM6006.protect == 0U);
    assert(g_gymba_state.yaw_fb_lost == 1U && DM6006.out == 0);
    assert(g_gymba_state.pitch_fb_lost == 0U && DM4310_Pitch.out != 0);
    assert(g_shooter_state.active == 1U && g_shooter_state.stir_steps == 1U);

    yaw_frame(0.0f, 0.0f);
    Gymba_Run();
    assert(g_gymba_state.yaw_fb_lost == 0U);
    for (int i = 0; i < 30; ++i)
    {
        ++tick;
        pitch_frame(0.0f, 0.0f);
        wheel_frame(0, 5000);
        wheel_frame(1, 5000);
        wheel_frame(2, 5000);
        dial_frame(0.0f, 0.0f);
        DM6006_Judge();
        StateUpdate();
        assert(state.rc_state == FINE && state.shoot_state == PUSH);
        Gymba_Fine();
        Shoot_Push();
        Gymba_Run();
        Shoot_Run();
    }
    assert(g_gymba_state.yaw_fb_lost == 1U && DM6006.out == 0);
    assert(g_gymba_state.pitch_fb_lost == 0U && g_shooter_state.active == 1U);
}

int main(void)
{
    test_feedforward_settings_and_limits(); fprintf(stderr, "ok: feedforward settings/limits\n");
    test_reverse_wheel_interlock(); fprintf(stderr, "ok: reverse wheel interlock\n");
    test_enable_frame_topology();   fprintf(stderr, "ok: enable frames topology\n");
    test_pitch_decode_and_direction(); fprintf(stderr, "ok: pitch protocol position/direction\n");
    test_pitch_control_frame();     fprintf(stderr, "ok: pitch control MIT frame\n");
    test_top_state_machine();       fprintf(stderr, "ok: top state machine\n");
    test_pitch_limits_and_trip();   fprintf(stderr, "ok: pitch limits/trip\n");
    test_yaw_stall();               fprintf(stderr, "ok: yaw stall latch\n");
    test_shooter();                 fprintf(stderr, "ok: shooter ramp/fire/dir-fault\n");
    test_judges();                  fprintf(stderr, "ok: judges/auto-recover\n");
    test_no_yaw_feedback();         fprintf(stderr, "ok: no yaw feedback isolation\n");
    puts("PASS: CAN1/CAN2 topology, DM4310 pitch PID/MIT, limits/trip, yaw stall latch, "
         "shooter ramp/interlocks/steps, judges and auto-recover, Protect_Judge");
    return 0;
}
