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
#include "safety.h"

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

static const CAN_TxFrame_t *last_frame_with_tail(QueueHandle_t q, uint32_t id, uint8_t tail)
{
    for (int i = log_n - 1; i >= 0; --i)
    {
        if (log_frames[i].q == q && log_frames[i].frame.id == id &&
            log_frames[i].frame.data[7] == tail)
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

static void dm_frame_range(uint8_t id, float p_min, float p_max,
                           float pos, float vel, float tor,
                           uint8_t err, uint8_t temp, uint8_t out[8])
{
    const uint16_t p = f2u(pos, p_min, p_max, 16);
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

/* pitch (DM4310 on CAN2, MIT): CAN ID 0x06 -> feedback id nibble 6 */
static void pitch_frame(float pos, float vel)
{
    uint8_t f[8];
    dm_frame_range((uint8_t)(GIMBAL_PITCH_MOTOR_ID & 0x0FU),
                   PITCH_DM_P_MIN, PITCH_DM_P_MAX,
                   pos, vel, 0.0f, 0U, 30U, f);
    DM4310_PitchParaHandle(&DM4310_Pitch, f);
}

/* dial (DM4310 on CAN3, POS_VEL): CAN ID 0x108 -> feedback id nibble 8 */
static void dial_frame(float pos, float vel)
{
    uint8_t f[8];
    /* pos/vel 参数是机构坐标；DIAL_DIRECTION=-1 时协议反馈是它的反号 */
    const float motor_pos = pos * (float)DIAL_DIRECTION;
    const float motor_vel = vel * (float)DIAL_DIRECTION;
    dm_frame_range((uint8_t)(DIAL_MOTOR_ID & 0x0FU), DIAL_P_MIN, DIAL_P_MAX,
                   motor_pos, motor_vel, 0.0f, 0U, 30U, f);
    DM4310Motor_ParaHandle(&DM4310, f);
}

/* DJI3508 feedback: big-endian angle | rpm | current | temp */
static void wheel_frame(int i, int16_t rpm)
{
    /* C620 feedback rpm keeps its raw sign; only output current is multiplied by dir. */
    uint8_t f[8] = {0, 0, (uint8_t)((uint16_t)rpm >> 8), (uint8_t)(rpm & 0xFF), 0, 0, 30, 0};
    DJI3508Motor_ParaHandle(&DJI3508[i], f);
}

static QueueHandle_t q_can1(void) { return CAN_Instance[SYSTEM_CAN1_INDEX].tx_queue; }
static QueueHandle_t q_can2(void) { return CAN_Instance[SYSTEM_CAN2_INDEX].tx_queue; }
static QueueHandle_t q_can3(void) { return CAN_Instance[SYSTEM_CAN3_INDEX].tx_queue; }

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
    Safety_Init();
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
    /* pitch：MIT，帧 ID 就是配置的 CAN ID 字面值 0x06；dial：位置速度，帧地址 0x108 */
    assert(GIMBAL_PITCH_CAN_ID == 0x06U && DIAL_CAN_ID == 0x08U);
    assert(GIMBAL_PITCH_MOTOR_ID == 0x06U && DIAL_MOTOR_ID == 0x108U);

    /* 初始化：yaw（MIT）使能在 CAN1；pitch（MIT）使能在 CAN2；拨盘是位置速度模式，初始化不使能 */
    const CAN_TxFrame_t *yaw_en = last_frame(q_can1(), GIMBAL_YAW_MOTOR_ID);
    const CAN_TxFrame_t *pitch_en = last_frame(q_can2(), GIMBAL_PITCH_MOTOR_ID);
    assert(yaw_en != NULL);
    assert(pitch_en != NULL);
    for (int i = 0; i < 7; ++i) assert(yaw_en->data[i] == 0xFFU);
    assert(yaw_en->data[7] == 0xFCU);
    for (int i = 0; i < 7; ++i) assert(pitch_en->data[i] == 0xFFU);
    assert(pitch_en->data[7] == 0xFCU);
    assert(last_frame_with_tail(q_can3(), DIAL_MOTOR_ID, 0xFCU) == NULL);

    /* STOP：拨盘是位置速度模式，必须发失能帧 0x108...0xFD，而不是 MIT 零力矩帧 */
    Shoot_Run();
    assert(last_frame_with_tail(q_can3(), DIAL_MOTOR_ID, 0xFDU) != NULL);
    assert(last_frame_with_tail(q_can3(), DIAL_MOTOR_ID, 0xFCU) == NULL);

    /* 进入 PUSH、还没有拨盘反馈时：立即补发使能帧 0x108...0xFC */
    state.shoot_speed = PUSH_SHOOT_SPEED;
    Shoot_Push();
    Shoot_Run();
    assert(last_frame_with_tail(q_can3(), DIAL_MOTOR_ID, 0xFCU) != NULL);

    /* pitch stays on CAN2; dial uses CAN3. */
    reset_all();
    clear_log();
    pitch_frame(0.0f, 0.0f);
    yaw_frame(0.0f, 0.0f);
    rc_drive(RC_SW_DOWN, RC_SW_DOWN);
    StateUpdate();
    state.shoot_speed = PUSH_SHOOT_SPEED;
    Gymba_Fine();
    Shoot_Push();
    ++tick;
    pitch_frame(0.0f, 0.0f);
    yaw_frame(0.0f, 0.0f);
    wheel_frame(0, 5000);
    wheel_frame(1, 5000);
    wheel_frame(2, 5000);
    dial_frame(0.0f, 0.0f);
    Gymba_Run();
    Shoot_Run();
    assert(last_frame(q_can2(), GIMBAL_PITCH_MOTOR_ID) != NULL);
    assert(last_frame(q_can3(), DIAL_MOTOR_ID) != NULL);
    assert(last_frame(q_can2(), DIAL_MOTOR_ID) == NULL);
    assert(last_frame(q_can1(), SHOOTER_FRIC_TX_ID) != NULL);
    /* Legacy yaw remains on CAN1. */
    assert(last_frame(q_can1(), GIMBAL_PITCH_MOTOR_ID) == NULL);
    assert(last_frame(q_can2(), GIMBAL_YAW_MOTOR_ID) == NULL);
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

    /* data[0] ID nibble is not re-checked: dispatch already matched the exact feedback CAN ID 0x16 */
    uint8_t bad[8];
    dm_frame_range(0x02U, PITCH_DM_P_MIN, PITCH_DM_P_MAX, 1.0f, 2.0f, 0.0f, 0U, 30U, bad);
    DM4310_PitchParaHandle(&DM4310_Pitch, bad);
    assert(DM4310_Pitch.feedback.FrameCounter == 2U);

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
 * 3. DM4310 pitch PID -> MIT bitfield frame (ID 0x06)
 * ============================================================ */
static float u2f(uint16_t raw, float mn, float mx, unsigned bits)
{
    return (float)raw * (mx - mn) / (float)((1U << bits) - 1U) + mn;
}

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
    assert(f->id == GIMBAL_PITCH_MOTOR_ID && f->id == 0x06U);
    assert(f->dlc == 8U && f->is_extended == 0U);

    /* MIT 位域：kp=kd=0，只用力矩，位置/速度也按 MIT 位域打包 */
    assert((f->data[3] & 0x0FU) == 0U && f->data[4] == 0U);
    assert(f->data[5] == 0U && (f->data[6] & 0xF0U) == 0U);
    near(unpack_pos(f), 0.1f, 0.001f);
    near(unpack_vel(f), 0.6f, 0.02f);
    /* speed command 0.6 rad/s from rest: torque = 0.6 * (KP + KI) for the first cycle */
    const float first_torque = 0.6f * (GIMBAL_PITCH_SPEED_KP + GIMBAL_PITCH_SPEED_KI);
    near(unpack_tor(f), first_torque, 0.01f);
    assert(abs((int)DM4310_Pitch.out - (int)(first_torque * 100.0f)) <= 1);  /* float rounding */

    /* large step held while blocked: speed command clamps, integral drives torque to its limit */
    DM4310_Pitch.targetangle = 2.0f;
    for (int i = 0; i < 20; ++i) DM4310_PitchControl();
    near(unpack_vel(f), GIMBAL_PITCH_POS_OUT_MAX, 0.02f);
    /* anti-windup stops integrating one step before the cap */
    near(unpack_tor(f), GIMBAL_PITCH_SPEED_OUT_MAX, 0.15f);

    /* release: zero torque MIT frame and target anchored to measured */
    DM4310_PitchRelease();
    near(unpack_tor(f), 0.0f, 0.006f);
    near(unpack_vel(f), 0.0f, 0.008f);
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
    /* 回绕后的 3.283 被 MIT 协议量程 ±3.14 钳到 P_MAX */
    near(unpack_pos(f), PITCH_DM_P_MAX, 0.001f);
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

    /* s2 DOWN(3) + s1 UP(1) -> FINE + LOAD */
    rc_drive(RC_SW_UP, RC_SW_DOWN);
    StateUpdate();
    assert(state.rc_state == FINE && state.shoot_state == LOAD);
    near(state.shoot_speed, 0.0f, 0.0f);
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
 * 5. Gimbal pitch continuous rotation / lead clamp / feedback loss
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

static void test_pitch_unlimited(void)
{
    reset_all();
    clear_log();
    pitch_frame(0.0f, 0.0f);
    yaw_frame(0.0f, 0.0f);
    DM4310_PitchRelease();
    rc_drive(RC_SW_UP, RC_SW_DOWN);   /* FINE */

    /* feedback follows target: no absolute limit, target passes the old 20 deg */
    rc_ctrl.rc.ch1 = 660;
    float real = 0.0f;
    for (int i = 0; i < 900; ++i)
    {
        gymba_loop_step(real, 0.0f);
        real = DM4310_Pitch.targetangle;
    }
    near(DM4310_Pitch.targetangle, 0.9f, 0.01f);
    assert(g_gymba_state.pitch_trip == 0U && !Safety_IsLocked());

    /* blocked: target leads measured by at most GYMBA_PITCH_MAX_LEAD_RAD */
    for (int i = 0; i < 900; ++i)
    {
        gymba_loop_step(real, 0.0f);
    }
    near(DM4310_Pitch.targetangle - DM4310_Pitch.realangle, GYMBA_PITCH_MAX_LEAD_RAD, 0.002f);
    near(DM4310_Pitch.speedPID->forfeed_param, 0.0f, 0.0f);

    /* frame routing during run: pitch on CAN2, yaw on CAN1 */
    clear_log();
    gymba_loop_step(0.0f, 0.0f);
    assert(count_frames(q_can2(), GIMBAL_PITCH_MOTOR_ID) == 1);
    assert(count_frames(q_can1(), GIMBAL_YAW_MOTOR_ID) == 1);
    assert(count_frames(q_can1(), GIMBAL_PITCH_MOTOR_ID) == 0);
    assert(count_frames(q_can2(), GIMBAL_YAW_MOTOR_ID) == 0);

    /* across +pi: target wraps to the negative side but still drives forward */
    pitch_frame(3.1f, 0.0f);
    Gymba_Release();
    for (int i = 0; i < 600; ++i)
    {
        gymba_loop_step(3.1f, 0.0f);
    }
    assert(DM4310_Pitch.targetangle < -2.0f);
    near(DM4310_Pitch.targetangle + 6.2831853f - 3.1f, GYMBA_PITCH_MAX_LEAD_RAD, 0.003f);
    assert(DM4310_Pitch.out > 0);
    assert((Safety_GetFaultDetail() & SAFETY_DETAIL_PITCH_RANGE) == 0U);
    assert(state.rc_state == FINE);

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

    /* 100 cycles with wheels standing still: ramp 20 rad/s^2 * 0.001 s = 0.02 per step.
     * FIRE_REQUIRES_FRIC_READY == 0: dial starts stepping in PUSH without wheel feedback. */
    for (int i = 0; i < 100; ++i) shooter_loop(0, 0, 0, 0.0f);
    near(g_shooter_state.fric_cmd_rad_s, 2.0f, 0.021f);
    assert(g_shooter_state.stir_steps == 1U);
    assert(g_shooter_state.firing == 0U && g_shooter_state.blocked == 0U);
    near(DM4310.targetangle, SHOOT_STIR_STEP_LARGE_RAD, 0.002f); /* 第一格：大角度 */
    near((float)DJI3508[0].targetrotationrate, g_shooter_state.fric_cmd_rad_s, 1e-3f);

    /* 拨盘控制帧必须是 POS_VEL 的 0x108：小端 float P_des + 小端 float V_des */
    {
        const CAN_TxFrame_t *dial_tx = last_frame(q_can3(), DIAL_MOTOR_ID);
        assert(dial_tx != NULL && dial_tx->dlc == 8U && dial_tx->is_extended == 0);
        float p_des = 0.0f, v_des = 0.0f;
        memcpy(&p_des, &dial_tx->data[0], sizeof(p_des));
        memcpy(&v_des, &dial_tx->data[4], sizeof(v_des));
        /* DIAL_DIRECTION=-1：协议下发的 P_des 是机构坐标目标的反号 */
        near(p_des, DM4310.targetangle * (float)DIAL_DIRECTION, 1e-4f);
        assert(v_des > 0.0f && v_des <= DIAL_POS_OUT_MAX);
    }

    /* routing: friction on CAN1 (0x200), dial on CAN3 (0x108) */
    clear_log();
    shooter_loop(0, 0, 0, 0.0f);
    assert(count_frames(q_can1(), SHOOTER_FRIC_TX_ID) == 1);
    assert(count_frames(q_can3(), DIAL_MOTOR_ID) == 1);
    assert(count_frames(q_can2(), DIAL_MOTOR_ID) == 0);
    assert(count_frames(q_can2(), SHOOTER_FRIC_TX_ID) == 0);
    assert(count_frames(q_can1(), DIAL_MOTOR_ID) == 0);

    /* 拨盘还在原点 -> 未到位，不拨下一格 */
    const int16_t rpm = (int16_t)PUSH_SHOOT_SPEED;
    shooter_loop(rpm, rpm, rpm, 0.0f);
    assert(g_shooter_state.firing == 0U && g_shooter_state.stir_steps == 1U);

    /* 大角度到位 -> 进入大小角度之间的 1s 停顿 */
    const float first_target = DM4310.targetangle;
    shooter_loop(rpm, rpm, rpm, first_target);
    assert(g_shooter_state.firing == 0U && g_shooter_state.stir_steps == 1U);
    for (uint32_t i = 1U; i < SHOOT_STIR_GAP_MS; ++i)
    {
        shooter_loop(rpm, rpm, rpm, first_target);
        assert(g_shooter_state.firing == 0U && g_shooter_state.stir_steps == 1U);
    }

    /* 1s 到 -> 第二格：小角度，交替 */
    shooter_loop(rpm, rpm, rpm, first_target);
    assert(g_shooter_state.firing == 1U && g_shooter_state.stir_steps == 2U);
    near(DM4310.targetangle, first_target + SHOOT_STIR_STEP_SMALL_RAD, 0.002f);

    /* 还没到第二格 -> 不拨第三格 */
    shooter_loop(rpm, rpm, rpm, first_target);
    assert(g_shooter_state.firing == 0U && g_shooter_state.stir_steps == 2U);

    /* 小角度到位 -> 进入周期之间的 3s 停顿 */
    const float second_target = DM4310.targetangle;
    shooter_loop(rpm, rpm, rpm, second_target);
    assert(g_shooter_state.firing == 0U && g_shooter_state.stir_steps == 2U);
    for (uint32_t i = 1U; i < SHOOT_STIR_CYCLE_GAP_MS; ++i)
    {
        shooter_loop(rpm, rpm, rpm, second_target);
        assert(g_shooter_state.firing == 0U && g_shooter_state.stir_steps == 2U);
    }

    /* 3s 到 -> 第三格：下一周期切回大角度 */
    shooter_loop(rpm, rpm, rpm, second_target);
    assert(g_shooter_state.firing == 1U && g_shooter_state.stir_steps == 3U);
    near(DM4310.targetangle, second_target + SHOOT_STIR_STEP_LARGE_RAD, 0.002f);

    /* 还没到第三格 -> 不拨第四格 */
    shooter_loop(rpm, rpm, rpm, second_target);
    assert(g_shooter_state.firing == 0U && g_shooter_state.stir_steps == 3U);

    /* READY: wheels hold target, dial not fired */
    state.shoot_speed = READY_SHOOT_SPEED;
    Shoot_Ready();
    assert(g_shooter_state.mode == 1U);
    clear_log();    /* 前面 1s/3s 停顿的循环已把固定容量的测试日志填满 */
    for (int i = 0; i < 5; ++i) shooter_loop(rpm, rpm, rpm, DM4310.targetangle);
    assert(g_shooter_state.firing == 0U && g_shooter_state.blocked == 0U);
    assert(g_shooter_state.stir_steps == 3U);
    /* READY 不再驱动拨盘：输出归零，目标锚回实测 */
    near(DM4310.out, 0.0f, 0.0f);
    near(DM4310.targetangle, DM4310.realangle, 1e-6f);
    const CAN_TxFrame_t *ready_dial = last_frame(q_can3(), DIAL_MOTOR_ID);
    assert(ready_dial != NULL);
    for (int i = 0; i < 7; ++i) assert(ready_dial->data[i] == 0xFFU);
    assert(ready_dial->data[7] == 0xFDU);

    /* STOP/BLOCK releases both friction and dial */
    Shoot_Block();
    shooter_loop(0, 0, 0, DM4310.targetangle);
    assert(g_shooter_state.mode == 0U && g_shooter_state.active == 0U);
    for (int i = 0; i < 3; ++i) near((float)DJI3508[i].out, 0.0f, 0.0f);
    near(DM4310.out, 0.0f, 0.0f);
    assert(DM4310.targetangle == DM4310.realangle);

    /* direction is handled by current polarity only; negative feedback must not lock the wheels */
    state.shoot_speed = PUSH_SHOOT_SPEED;
    Shoot_Push();
    for (int i = 0; i < 230; ++i) shooter_loop(-500, 5000, 5000, 0.0f);
    assert(g_shooter_state.dir_fault_mask == 0U);
    assert(g_shooter_state.fric_enabled == 1U);
    assert(g_shooter_state.fric_cmd_rad_s > 2.0f);
    assert(DJI3508[0].out != 0);

    /* entering STOP/BLOCK keeps the fault mask clear */
    Shoot_Block();
    assert(g_shooter_state.dir_fault_mask == 0U);
}

/* ============================================================
 * 8. Motor judges / fault latch / Protect_Judge integration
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

    /* Clean feedback cannot clear a latched fault. */
    for (int i = 0; i < 299; ++i)
    {
        pitch_frame(0.0f, 0.0f);
        DM4310_PitchJudge();
        assert(DM4310_Pitch.protect == 1U);
    }
    pitch_frame(0.0f, 0.0f);
    DM4310_PitchJudge();
    assert(DM4310_Pitch.protect == 1U);
    assert(Safety_GetFaultDetail() & SAFETY_DETAIL_PITCH_OVERSPEED);

    /* ---- pitch slowly climbing against gravity (0.1 rad/s, saturated torque): not a stall ---- */
    reset_all();
    pitch_frame(0.0f, 0.0f);
    DM4310_PitchJudge();
    for (int i = 0; i < 3000; ++i)
    {
        const float climb = 0.0001f * (float)i;
        pitch_frame(climb, 0.1f);
        DM4310_Pitch.targetangle = climb + GYMBA_PITCH_MAX_LEAD_RAD;
        DM4310_Pitch.out = (int16_t)(GIMBAL_PITCH_SPEED_OUT_MAX * 100.0f);
        DM4310_PitchJudge();
        assert(DM4310_Pitch.protect == 0U);
    }
    assert(!(Safety_GetFaultDetail() & SAFETY_DETAIL_PITCH_STALL));

    /* ---- DM4310_Pitch stall: err>=0.3 rad, speed<=0.3 rad/s, torque saturated, no progress ---- */
    reset_all();
    pitch_frame(0.0f, 0.0f);
    DM4310_PitchJudge();
    DM4310_Pitch.targetangle = 1.0f;
    DM4310_Pitch.realangle = 0.0f;
    DM4310_Pitch.out = (int16_t)(GIMBAL_PITCH_SPEED_OUT_MAX * 100.0f);
    for (int i = 0; i < 599; ++i)
    {
        pitch_frame(0.0f, 0.0f);
        DM4310_PitchJudge();
        assert(DM4310_Pitch.protect == 0U);
    }
    pitch_frame(0.0f, 0.0f);
    DM4310_PitchJudge();
    assert(DM4310_Pitch.protect == 1U);
    /* Clearing the stall condition does not unlock. */
    DM4310_Pitch.targetangle = 0.0f;
    DM4310_Pitch.out = 0;
    for (int i = 0; i < 301; ++i)
    {
        pitch_frame(0.0f, 0.0f);
        DM4310_PitchJudge();
    }
    assert(DM4310_Pitch.protect == 1U);
    assert(Safety_GetFaultDetail() & SAFETY_DETAIL_PITCH_STALL);

    /* ---- DJI3508 stall: 150 fresh samples, no automatic recovery ---- */
    reset_all();
    wheel_frame(0, 0);       /* 先收到首帧，FrameCounter 从 0 变 1 后再注入故障指令 */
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
        assert(DJI3508[0].protect == 1U);
    }
    assert(Safety_GetFaultDetail() & SAFETY_DETAIL_FRIC_STALL_L);

    /* ---- DM4310 dial (POS_VEL): no external stall trip; slow start / stall-like
     *      condition must not set protect (motor own overload protection handles it) ---- */
    dial_frame(0.0f, 0.0f);  /* 先收到首帧，避免 FrameCounter==0 的运行期清零把注入值清掉 */
    DM4310.targetangle = 1.0f;
    DM4310.realangle = 0.0f;
    DM4310.out = 900;
    DM4310.protect = 0U;
    for (int i = 0; i < 800; ++i)
    {
        dial_frame(0.0f, 0.0f);
        DM4310_Judge();
        assert(DM4310.protect == 0U);
    }

    /* over-speed (>= DIAL_POS_OUT_MAX * 1.5 = 30 rad/s) still protects after 50 ms */
    for (int i = 0; i < 49; ++i)
    {
        dial_frame(0.0f, 30.0f);
        DM4310_Judge();
        assert(DM4310.protect == 0U);
    }
    dial_frame(0.0f, 30.0f);
    DM4310_Judge();
    assert(DM4310.protect == 1U);
    DM4310.targetangle = 0.0f;
    DM4310.out = 0;
    for (int i = 0; i < 301; ++i)
    {
        dial_frame(0.0f, 0.0f);
        DM4310_Judge();
    }
    assert(DM4310.protect == 1U);
    assert(Safety_GetFaultDetail() & SAFETY_DETAIL_DIAL_OVERSPEED);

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

    /* Shooter faults stop firing without releasing pitch. */
    reset_all();
    rc_drive(RC_SW_DOWN, RC_SW_DOWN);
    StateUpdate();
    assert(state.rc_state == FINE && state.shoot_state == PUSH);

    Safety_Latch(SAFETY_DETAIL_FRIC_STALL_U);
    StateUpdate();
    assert(state.rc_state == FINE && state.shoot_state == STOP);
    assert(!Safety_VehicleStopRequired());

    Safety_Latch(SAFETY_DETAIL_PITCH_STALL);
    StateUpdate();
    assert(state.rc_state == PROTECT && state.shoot_state == STOP);
    near(state.shoot_speed, 0.0f, 0.0f);
    near(state.gymba_yaw_angle_step, 0.0f, 0.0f);
    near(state.gymba_pitch_angle_step, 0.0f, 0.0f);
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

    /* pitch target at the lead limit: outward feedforward is cleared, inward kept */
    rc_drive(RC_SW_UP, RC_SW_DOWN);
    pitch_frame(0.0f, 0.0f);
    StateUpdate();
    Gymba_Release();
    Gymba_Fine();
    DM4310_Pitch.targetangle = GYMBA_PITCH_MAX_LEAD_RAD;
    rc_ctrl.rc.ch1 = 660;
    Gymba_Run();
    near(DM4310_Pitch.speedPID->forfeed_param, 0.0f, 0.0f);
    rc_ctrl.rc.ch1 = -660;
    ++tick;
    pitch_frame(0.0f, 0.0f);
    Gymba_Run();
    near(DM4310_Pitch.speedPID->forfeed_param, -1.0f, 0.0f);

    pitch_frame(0.0f, 0.0f);
    DM4310_Pitch.targetangle = -GYMBA_PITCH_MAX_LEAD_RAD;
    Gymba_Run();
    near(DM4310_Pitch.speedPID->forfeed_param, 0.0f, 0.0f);
    rc_ctrl.rc.ch1 = 660;
    ++tick;
    pitch_frame(0.0f, 0.0f);
    Gymba_Run();
    near(DM4310_Pitch.speedPID->forfeed_param, 1.0f, 0.0f);
}

static void test_push_steps_ignoring_wheel_feedback(void)
{
    for (int wheel = 0; wheel < 3; ++wheel)
    {
        reset_all();
        state.shoot_speed = PUSH_SHOOT_SPEED;
        Shoot_Push();
        int16_t rpm[3] = {5000, 5000, 5000};
        rpm[wheel] = -5000;
        shooter_loop(rpm[0], rpm[1], rpm[2], 0.0f);
        /* 当前需求：PUSH 只要求拨盘反馈有效，不等三轮到速 */
        assert(g_shooter_state.firing == 1U);
        assert(g_shooter_state.blocked == 0U);
        assert(g_shooter_state.stir_steps == 1U);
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

/* 摩擦轮反向后 out 为负：CAN 帧必须发负电流的补码，不能因 float→uint16 直接转换变成 0 */
static void test_friction_negative_current_pack(void)
{
    reset_all();
    clear_log();

    DJI3508[0].out = -3413.0f;
    DJI3508[1].out = 1234.0f;
    DJI3508[2].out = 0.0f;
    DJI3508Send(q_can1());

    const CAN_TxFrame_t *f = last_frame(q_can1(), SHOOTER_FRIC_TX_ID);
    assert(f != NULL);
    assert(f->data[0] == 0xF2U && f->data[1] == 0xABU); /* -3413 = 0xF2AB */
    assert(f->data[2] == 0x04U && f->data[3] == 0xD2U); /*  1234 = 0x04D2 */
    assert(f->data[4] == 0x00U && f->data[5] == 0x00U);
}

/* PROTECT 状态：轮速不为零时输出制动电流，速度为 0 后回零 */
static void test_protect_emergency_brake(void)
{
    reset_all();
    clear_log();
    state.rc_state = PROTECT;

    wheel_frame(0, 3000);   /* 1 号轮：正转速 */
    wheel_frame(1, 1000);   /* 2 号轮：正转速 */
    wheel_frame(2, 2000);   /* 3 号轮：正转速 */
    Shoot_Run();

    assert(DJI3508[0].out < 0.0f && DJI3508[0].out >= -SHOOT_FRIC_PROTECT_BRAKE_CURRENT_MAX);
    assert(DJI3508[1].out < 0.0f && DJI3508[1].out >= -SHOOT_FRIC_PROTECT_BRAKE_CURRENT_MAX);
    assert(DJI3508[2].out < 0.0f && DJI3508[2].out >= -SHOOT_FRIC_PROTECT_BRAKE_CURRENT_MAX);
    near(DJI3508[0].targetrotationrate, 0.0f, 0.0f);

    const CAN_TxFrame_t *f = last_frame(q_can1(), SHOOTER_FRIC_TX_ID);
    assert(f != NULL);
    const int16_t cur0 = (int16_t)(((uint16_t)f->data[0] << 8) | f->data[1]);
    const int16_t cur1 = (int16_t)(((uint16_t)f->data[2] << 8) | f->data[3]);
    const int16_t cur2 = (int16_t)(((uint16_t)f->data[4] << 8) | f->data[5]);
    assert(cur0 < 0 && cur1 < 0 && cur2 < 0);

    /* 速度回到 0 -> 制动电流归零 */
    wheel_frame(0, 0);
    wheel_frame(1, 0);
    wheel_frame(2, 0);
    Shoot_Run();
    for (int i = 0; i < 3; ++i) near(DJI3508[i].out, 0.0f, 0.0f);

    /* 回差：已停稳后 0.33rad/s(60rpm) 不重新投入制动，避免零速附近来回触发 */
    wheel_frame(0, 60);
    wheel_frame(1, 0);
    wheel_frame(2, 0);
    Shoot_Run();
    near(DJI3508[0].out, 0.0f, 0.0f);

    /* 高于 START(0.5rad/s) 才重新投入；低速按比例收回，不是满幅硬切 */
    wheel_frame(0, 120);    /* ≈0.661rad/s */
    Shoot_Run();
    const float low_speed = (120.0f / 60.0f) * 2.0f * 3.1415926535f / (float)DJI3508_REDUCTIONRATIO;
    assert(DJI3508[0].out < 0.0f && DJI3508[0].out > -SHOOT_FRIC_PROTECT_BRAKE_CURRENT_MAX * 0.5f);
    near(DJI3508[0].out, -low_speed * SHOOT_FRIC_PROTECT_BRAKE_KP, 60.0f);

    /* 回到 0 退出制动 */
    wheel_frame(0, 0);
    Shoot_Run();
    near(DJI3508[0].out, 0.0f, 0.0f);
}

/* LOAD：保持档位时拨盘以固定低速持续向上推，没有时间上限；卡住时目标不无限累加 */
static void test_load_state(void)
{
    reset_all();
    clear_log();
    Shoot_Load();
    assert(g_shooter_state.mode == 3U && g_shooter_state.active == 1U);
    assert(g_shooter_state.fric_enabled == 0U);

    shooter_loop(0, 0, 0, 0.0f);
    assert(g_shooter_state.load_running == 1U && g_shooter_state.load_done == 0U);
    near(DM4310.targetangle, SHOOT_LOAD_SPEED_RAD_S * SHOOT_PERIOD_S, 0.002f);
    for (int i = 0; i < 3; ++i) near((float)DJI3508[i].out, 0.0f, 0.0f);

    for (uint32_t i = 1U; i < 5000U; ++i)
    {
        Shoot_Load();
        shooter_loop(0, 0, 0, DM4310.targetangle);
        assert(g_shooter_state.load_running == 1U);
    }
    near(DM4310.targetangle, SHOOT_LOAD_SPEED_RAD_S * SHOOT_PERIOD_S * 5000.0f, 0.01f);

    /* 卡住：反馈不动，目标领先到 SHOOT_STIR_MAX_PENDING_RAD 后停止累加 */
    shooter_loop(0, 0, 0, DM4310.targetangle);
    const float stuck = DM4310.realangle;
    for (int i = 0; i < 1000; ++i) shooter_loop(0, 0, 0, stuck);
    assert(g_shooter_state.load_running == 0U);
    const float lead = DM4310.targetangle - DM4310.realangle;
    assert(lead > SHOOT_STIR_MAX_PENDING_RAD - 0.01f && lead < SHOOT_STIR_MAX_PENDING_RAD + 0.002f);

    /* 卡弹解除：反馈跟上后继续推 */
    shooter_loop(0, 0, 0, DM4310.targetangle);
    assert(g_shooter_state.load_running == 1U);

    /* 离开 LOAD 即释放，再进入从当前实测位置重新开始 */
    Shoot_Block();
    clear_log();
    shooter_loop(0, 0, 0, DM4310.targetangle);
    const CAN_TxFrame_t *stop_frame = last_frame(q_can3(), DIAL_MOTOR_ID);
    assert(stop_frame != NULL && stop_frame->data[7] == 0xFDU);
    assert(g_shooter_state.load_running == 0U && g_shooter_state.load_done == 0U);
    Shoot_Load();
    shooter_loop(0, 0, 0, DM4310.targetangle);
    assert(g_shooter_state.load_running == 1U);

    Shoot_Ready();
    clear_log();
    shooter_loop(0, 0, 0, DM4310.targetangle);
    stop_frame = last_frame(q_can3(), DIAL_MOTOR_ID);
    assert(stop_frame != NULL && stop_frame->data[7] == 0xFDU);
    assert(g_shooter_state.load_running == 0U);

    Shoot_Load();
    shooter_loop(0, 0, 0, DM4310.targetangle);
    tick += SHOOT_FB_TIMEOUT_MS + 1U;
    Shoot_Run();
    assert(g_shooter_state.load_running == 0U && g_shooter_state.dial_fb_lost == 1U);
    shooter_loop(0, 0, 0, -1.0f);
    assert(g_shooter_state.load_running == 1U);
    near(DM4310WrapPosition(DM4310.targetangle - DM4310.realangle),
         SHOOT_LOAD_SPEED_RAD_S * SHOOT_PERIOD_S, 0.0001f);

    Shoot_Block();
    Shoot_Load();
    float position = DIAL_P_MAX - 0.02f;
    for (int i = 0; i < 200; ++i)
    {
        Shoot_Load();
        shooter_loop(0, 0, 0, position);
        const float delta = DM4310WrapPosition(DM4310.targetangle - position);
        assert(delta > -0.004f && delta < 0.004f);
        assert(g_shooter_state.load_running == 1U);
        position = DM4310.targetangle;
    }
    assert(DM4310.targetangle < DIAL_P_MIN + 0.2f);
}

/* 拨盘 realangle/target 到 +PMAX 后跳回 -PMAX：加角度超过上界要减 2*PMAX */
static void test_dial_position_wrap(void)
{
    const float span = DIAL_P_MAX - DIAL_P_MIN;
    const float old_angle = DIAL_P_MAX - 0.5f;
    const float inc = SHOOT_STIR_STEP_LARGE_RAD;
    near(DM4310WrapPosition(old_angle + inc),
         old_angle + inc - span, 0.0005f);
    near(DM4310WrapPosition(DIAL_P_MIN - 0.3f),
         DIAL_P_MAX - 0.3f, 0.0005f);
    near(DM4310WrapPosition(DIAL_P_MAX), DIAL_P_MAX, 0.0f);

    /* DM4310Control 发出去的 P_des 同样必须在 ±PMAX 内，不能给到 106.8+ 的越界值 */
    reset_all();
    DM4310.realangle = DIAL_P_MAX - 0.1f;
    DM4310.targetangle = DIAL_P_MAX - 0.05f;
    DM4310.positionPID->integral = 0.0f;
    DM4310.positionPID->last_error = 0.0f;
    DM4310.positionPID->prev_error = 0.0f;
    DM4310Control();
    float p_des = 0.0f;
    memcpy(&p_des, &DM4310.can_txframe.data[0], sizeof(p_des));
    assert(p_des >= DIAL_P_MIN && p_des <= DIAL_P_MAX);
}

/* 电机重新上电时 FrameCounter 从 0 开始：旧角度/目标/输出/PID 必须清零，
 * 不能拿断电前的旧角度和旧目标继续控制。 */
static void test_frame_counter_zero_reset(void)
{
    reset_all();
    DM4310.targetangle = 3.0f;
    DM4310.realangle = 2.0f;
    DM4310.realrotationrate = 5.0f;
    DM4310.targetrotationrate = 5.0f;
    DM4310.out = 321;
    DM4310.protect = 1U;
    DM4310.error_id = 1U;
    DM4310.positionPID->integral = 7.0f;
    DM4310.speedPID->integral = 8.0f;
    assert(DM4310.feedback.FrameCounter == 0U);

    dial_frame(0.25f, 0.0f);
    assert(DM4310.feedback.FrameCounter == 1U);
    assert(DM4310.targetangle == 0.0f && DM4310.targetrotationrate == 0.0f);
    near(DM4310.realangle, 0.25f, 0.007f);
    near(DM4310.realrotationrate, 0.0f, 0.02f);
    near(DM4310.out, 0.0f, 0.0f);
    assert(DM4310.protect == 0U);
    near(DM4310.positionPID->integral, 0.0f, 0.0f);
    near(DM4310.speedPID->integral, 0.0f, 0.0f);

    /* 反馈超时也会把该电机 FrameCounter 清 0（下一拍起清零运行期数据） */
    reset_all();
    state.shoot_speed = PUSH_SHOOT_SPEED;
    Shoot_Push();
    shooter_loop(0, 0, 0, 0.0f);
    assert(DM4310.feedback.FrameCounter == 1U && DJI3508[0].feedback.FrameCounter == 1U);
    tick += SHOOT_FB_TIMEOUT_MS + 1U;
    Shoot_Run();
    assert(DM4310.feedback.FrameCounter == 0U && DJI3508[0].feedback.FrameCounter == 0U);
    near(DM4310.targetangle, 0.0f, 0.0f);
    near(DM4310.realangle, 0.0f, 0.0f);
}

int main(void)
{
    test_feedforward_settings_and_limits(); fprintf(stderr, "ok: feedforward settings/limits\n");
    test_push_steps_ignoring_wheel_feedback(); fprintf(stderr, "ok: PUSH steps without wheel gate\n");
    test_enable_frame_topology();   fprintf(stderr, "ok: enable frames topology\n");
    test_pitch_decode_and_direction(); fprintf(stderr, "ok: pitch protocol position/direction\n");
    test_pitch_control_frame();     fprintf(stderr, "ok: pitch control MIT frame\n");
    test_top_state_machine();       fprintf(stderr, "ok: top state machine\n");
    test_pitch_unlimited();         fprintf(stderr, "ok: pitch unlimited/lead clamp\n");
    test_yaw_stall();               fprintf(stderr, "ok: yaw stall latch\n");
    test_shooter();                 fprintf(stderr, "ok: shooter ramp/fire/dir-fault\n");
    test_judges();                  fprintf(stderr, "ok: judges/manual-reset latch\n");
    test_no_yaw_feedback();         fprintf(stderr, "ok: no yaw feedback isolation\n");
    test_friction_negative_current_pack(); fprintf(stderr, "ok: negative friction current pack\n");
    test_protect_emergency_brake(); fprintf(stderr, "ok: PROTECT emergency brake\n");
    test_load_state();              fprintf(stderr, "ok: LOAD continuous push/jam hold\n");
    test_dial_position_wrap();      fprintf(stderr, "ok: dial PMAX wrap\n");
    test_frame_counter_zero_reset(); fprintf(stderr, "ok: FrameCounter zero runtime reset\n");
    puts("PASS: CAN1/CAN2/CAN3 topology, pitch MIT + dial POS_VEL, pitch unlimited/lead clamp, yaw stall latch, "
         "shooter ramp/interlocks/steps, latched judges, Protect_Judge");
    return 0;
}
