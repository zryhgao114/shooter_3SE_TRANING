#include <string.h>
#include <math.h>
#include <stdbool.h>

#include "FreeRTOS.h"
#include "task.h"

#include "Gymba_state.h"
#include "system.h"
#include "Remote_Control.h"
#include "DM6006.h"
#include "MG6012-i8.h"

/*
 * 云台状态机模块
 *
 * 任务侧只做三件事：
 *   按 state.rc_state 调 Gymba_Rough() / Gymba_Fine() / Gymba_Release()
 *   每 1ms 调一次 Gymba_Run()
 *
 * Rough/Fine 只把角度步长写进 g_gymba_state，Run 负责真正的控制。
 */

/* pitch 限位由 system.h 的“度”参数换算成 rad（模块内部用） */
#define GYMBA_PITCH_LIMIT_MIN_RAD   (GYMBA_PITCH_MIN_DEG * 0.0174533f)
#define GYMBA_PITCH_LIMIT_MAX_RAD   (GYMBA_PITCH_MAX_DEG * 0.0174533f)
#define GYMBA_PITCH_TRIP_MARGIN_RAD (GYMBA_PITCH_TRIP_MARGIN_DEG * 0.0174533f)

#define RAD2DEG                     57.29578f

GymbaState_t g_gymba_state;

/* 运行期内部状态（不需要给外部看） */
static yaw_state_t s_yaw_state;
static bool        s_pitch_trip;
static uint32_t    s_yaw_stall_ms;
static uint32_t    s_yaw_center_ms;
static int8_t      s_yaw_stall_dir;

static uint32_t    s_yaw_fc_last;
static uint32_t    s_pitch_fc_last;
static TickType_t  s_yaw_fc_tick;
static TickType_t  s_pitch_fc_tick;
static TickType_t  s_last_enable;
static TickType_t  s_pitch_enable_tick;

static float YawWrapPi(float angle)
{
    const float two_pi = 6.2831853f;
    angle = fmodf(angle + 3.14159265f, two_pi);
    if (angle < 0.0f) angle += two_pi;
    return angle - 3.14159265f;
}

static float StickNormalize(int16_t v)
{
    if (v > -GYMBA_RC_STICK_DEADZONE && v < GYMBA_RC_STICK_DEADZONE)
    {
        return 0.0f;
    }

    float n = (float)v / GYMBA_RC_STICK_MAX;
    if (n > 1.0f)  n = 1.0f;
    if (n < -1.0f) n = -1.0f;
    return n;
}

static void Gymba_ResetRuntime(void)
{
    s_yaw_state      = YAW_ST_RELEASED;
    s_pitch_trip     = false;
    s_yaw_stall_ms   = 0U;
    s_yaw_center_ms  = 0U;
    s_yaw_stall_dir  = 0;
}

/* 快/慢档：把 state 里的角度步长写进云台结构体 */
void Gymba_Rough(void)
{
    // 原速度映射参数（保留注释，已改用角度步长映射）：
    // float yaw   = fabsf(state.gymba_yaw_speed);
    // float pitch = fabsf(state.gymba_pitch_speed);
    float yaw   = fabsf(state.gymba_yaw_angle_step);
    float pitch = fabsf(state.gymba_pitch_angle_step);

    g_gymba_state.mode              = 1U;               /* ROUGH */
    // g_gymba_state.yaw_rate_rad_s    = yaw;
    // g_gymba_state.pitch_rate_rad_s  = pitch;
    g_gymba_state.yaw_angle_step_rad    = yaw;
    g_gymba_state.pitch_angle_step_rad  = pitch;

    DM6006.speedPID->forfeed = ROUGH_GYMBA_YAW_FOR_SPEED;
    MG6012_i8.speedPID->forfeed = ROUGH_GYMBA_PITCH_FOR_SPEED;

    if (!g_gymba_state.active)
    {
        /* 接管瞬间锚回实测，避免从上一状态跳变 */
        DM6006Release();
        MG6012_i8Release();
        Gymba_ResetRuntime();
        g_gymba_state.active = 1U;
    }
}

void Gymba_Fine(void)
{
    // 原速度映射参数（保留注释，已改用角度步长映射）：
    // float yaw   = fabsf(state.gymba_yaw_speed);
    // float pitch = fabsf(state.gymba_pitch_speed);
    float yaw   = fabsf(state.gymba_yaw_angle_step);
    float pitch = fabsf(state.gymba_pitch_angle_step);

    g_gymba_state.mode              = 0U;               /* FINE */
    // g_gymba_state.yaw_rate_rad_s    = yaw;
    // g_gymba_state.pitch_rate_rad_s  = pitch;
    g_gymba_state.yaw_angle_step_rad    = yaw;
    g_gymba_state.pitch_angle_step_rad  = pitch;

    DM6006.speedPID->forfeed = FINE_GYMBA_YAW_FOR_SPEED;
    MG6012_i8.speedPID->forfeed = FINE_GYMBA_PITCH_FOR_SPEED;

    if (!g_gymba_state.active)
    {
        DM6006Release();
        MG6012_i8Release();
        Gymba_ResetRuntime();
        g_gymba_state.active = 1U;
    }
}

/* 未接管/掉线/上锁：两轴零力矩 */
void Gymba_Release(void)
{
    g_gymba_state.active           = 0U;
    g_gymba_state.mode             = 0U;
    // 原速度映射参数（保留注释，已改用角度步长映射）：
    // g_gymba_state.yaw_rate_rad_s   = 0.0f;
    // g_gymba_state.pitch_rate_rad_s = 0.0f;
    g_gymba_state.yaw_angle_step_rad   = 0.0f;
    g_gymba_state.pitch_angle_step_rad = 0.0f;
    g_gymba_state.pitch_trip       = 0U;
    g_gymba_state.yaw_stall        = 0U;
    g_gymba_state.yaw_state        = (uint8_t)YAW_ST_RELEASED;

    Gymba_ResetRuntime();

    DM6006Release();
    MG6012_i8Release();
}

void Gymba_Init(void)
{
    memset(&g_gymba_state, 0, sizeof(g_gymba_state));
    g_gymba_state.pitch_limit_min_d = GYMBA_PITCH_LIMIT_MIN_RAD * RAD2DEG;
    g_gymba_state.pitch_limit_max_d = GYMBA_PITCH_LIMIT_MAX_RAD * RAD2DEG;

    s_yaw_fc_last   = 0U;
    s_pitch_fc_last = 0U;
    s_yaw_fc_tick   = 0U;
    s_pitch_fc_tick = 0U;
    Gymba_ResetRuntime();

    DM6006Enable(CAN_Instance[GIMBAL_YAW_CAN_INDEX].tx_queue);
    /* 先清错再使能：LK 上电瞬间可能已锁存欠压/过流，0x88 会被拒 */
    MG6012_i8ClearError(CAN_Instance[GIMBAL_PITCH_CAN_INDEX].tx_queue);
    MG6012_i8Enable(CAN_Instance[GIMBAL_PITCH_CAN_INDEX].tx_queue);

    s_last_enable = xTaskGetTickCount();
    s_pitch_enable_tick = s_last_enable;
    vTaskDelay(pdMS_TO_TICKS(10));
}

/* 1ms 整体运行：yaw 状态机 + pitch 限位 + 发帧 */
void Gymba_Run(void)
{
    RC_Ctrl_t rc;
    Remote_Get(&rc);

    const TickType_t now = xTaskGetTickCount();

    /* ---- 反馈判活 ---- */
    const uint32_t yaw_fc   = DM6006.feedback.FrameCounter;
    const uint32_t pitch_fc = MG6012_i8.feedback.FrameCounter;
    if (yaw_fc != s_yaw_fc_last)     { s_yaw_fc_last = yaw_fc;     s_yaw_fc_tick = now; }
    if (pitch_fc != s_pitch_fc_last) { s_pitch_fc_last = pitch_fc; s_pitch_fc_tick = now; }

    const bool yaw_fb   = (s_yaw_fc_last != 0U) &&
                          ((TickType_t)(now - s_yaw_fc_tick) < pdMS_TO_TICKS(GYMBA_FB_TIMEOUT_MS));
    const bool pitch_fb = (s_pitch_fc_last != 0U) &&
                          ((TickType_t)(now - s_pitch_fc_tick) < pdMS_TO_TICKS(GYMBA_FB_TIMEOUT_MS));

    g_gymba_state.yaw_fb_lost   = yaw_fb ? 0U : 1U;
    g_gymba_state.pitch_fb_lost = pitch_fb ? 0U : 1U;

    /* 达妙需要使能帧 */
    if ((TickType_t)(now - s_last_enable) >= pdMS_TO_TICKS(GYMBA_DM_ENABLE_PERIOD_MS))
    {
        s_last_enable = now;
        DM6006Enable(CAN_Instance[GIMBAL_YAW_CAN_INDEX].tx_queue);
    }

    /* MG6012 上电/初始化比主控慢，一次性 0x88 很容易丢；反馈没回来之前
     * 每 500ms 补一次清错 + 使能，等电机就绪后自动接上 */
    if (!pitch_fb)
    {
        if ((TickType_t)(now - s_pitch_enable_tick) >= pdMS_TO_TICKS(GYMBA_MG_ENABLE_PERIOD_MS))
        {
            s_pitch_enable_tick = now;
            MG6012_i8ClearError(CAN_Instance[GIMBAL_PITCH_CAN_INDEX].tx_queue);
            MG6012_i8Enable(CAN_Instance[GIMBAL_PITCH_CAN_INDEX].tx_queue);
        }
    }
    else
    {
        s_pitch_enable_tick = now;
    }

    if (!g_gymba_state.active)
    {
        /* 任务已经调过 Gymba_Release()；这里只刷新调试量并保持零力矩帧 */
        g_gymba_state.yaw_state      = (uint8_t)YAW_ST_RELEASED;
        g_gymba_state.yaw_stall      = 0U;
        g_gymba_state.yaw_target_rad = DM6006.targetangle;
        g_gymba_state.yaw_real_rad   = DM6006.realangle;
        g_gymba_state.yaw_err_rad    = YawWrapPi(DM6006.targetangle - DM6006.realangle);
    }
    else
    {
        /* ---- pitch 反馈侧硬限位 ---- */
        if (pitch_fb)
        {
            const float real = MG6012_i8.realangle;
            g_gymba_state.pitch_real_d = real * RAD2DEG;

            if (real > (GYMBA_PITCH_LIMIT_MAX_RAD + GYMBA_PITCH_TRIP_MARGIN_RAD) ||
                real < (GYMBA_PITCH_LIMIT_MIN_RAD - GYMBA_PITCH_TRIP_MARGIN_RAD))
            {
                if (!s_pitch_trip)
                {
                    ++g_gymba_state.pitch_trip_count;
                }
                s_pitch_trip = true;
            }
            else if (real <= GYMBA_PITCH_LIMIT_MAX_RAD && real >= GYMBA_PITCH_LIMIT_MIN_RAD)
            {
                if (s_pitch_trip)
                {
                    MG6012_i8Release();
                    s_pitch_trip = false;
                }
            }
        }
        g_gymba_state.pitch_trip = s_pitch_trip ? 1U : 0U;

        /* ---- yaw：POSITION / STALL / RELEASED ---- */
        bool yaw_stall = false;

        if (!yaw_fb)
        {
            s_yaw_state     = YAW_ST_RELEASED;
            DM6006Release();
            s_yaw_stall_ms  = 0U;
            s_yaw_center_ms = 0U;
            s_yaw_stall_dir = 0;
        }
        else
        {
            const float stick = StickNormalize(rc.rc.ch2);

            if (fabsf(stick) <= GYMBA_YAW_CENTER_STICK)
            {
                if (s_yaw_center_ms < 60000U) ++s_yaw_center_ms;
            }
            else
            {
                s_yaw_center_ms = 0U;
            }

            switch (s_yaw_state)
            {
            case YAW_ST_RELEASED:
                DM6006.targetangle = DM6006.realangle;
                s_yaw_state = YAW_ST_POSITION;
                break;

            case YAW_ST_POSITION:
                break;

            case YAW_ST_STALL:
                /*
                 * 解除锁存：摇杆回中满 150ms，或反向推。
                 * target -= stick * rate，stick 为正会让目标减小；
                 * err>0（目标在前方）时，反向推 = stick 为正。
                 */
                if ((s_yaw_center_ms >= GYMBA_YAW_CENTER_MS) ||
                    (fabsf(stick) >= GYMBA_YAW_STALL_REVERSE &&
                     ((s_yaw_stall_dir > 0 && stick > 0.0f) ||
                      (s_yaw_stall_dir < 0 && stick < 0.0f))))
                {
                    DM6006.targetangle = DM6006.realangle;
                    s_yaw_stall_ms  = 0U;
                    s_yaw_stall_dir = 0;
                    s_yaw_state = YAW_ST_POSITION;
                }
                break;

            default:
                s_yaw_state = YAW_ST_RELEASED;
                break;
            }

            if (s_yaw_state == YAW_ST_STALL)
            {
                DM6006Release();
                yaw_stall = true;
            }
            else if (s_yaw_state == YAW_ST_RELEASED)
            {
                DM6006Release();
            }
            else /* YAW_ST_POSITION */
            {
                // 角度映射：每 1ms 按摇杆归一化值累加角度步长。
                // 原速度映射（保留注释）：
                // DM6006.targetangle -= stick * g_gymba_state.yaw_rate_rad_s * GYMBA_PERIOD_S;
                DM6006.targetangle -= stick * g_gymba_state.yaw_angle_step_rad;
                DM6006.speedPID->forfeed_param = -stick;

                /* 不限制 yaw 绝对角度：目标角可以连续累加。
                 * DM6006Control 内部用 wrap_pi 取最近的一圈，目标超过
                 * ±12.5rad 的协议量程时仍按最近目标跟随，实现 360° 连续旋转。 */

                const float yaw_err = YawWrapPi(DM6006.targetangle - DM6006.realangle);

                if (fabsf(yaw_err) > GYMBA_YAW_STALL_ERR_RAD &&
                    fabsf(DM6006.realrotationrate) < GYMBA_YAW_STALL_SPEED_RAD)
                {
                    if (s_yaw_stall_ms < 60000U) ++s_yaw_stall_ms;
                }
                else
                {
                    s_yaw_stall_ms = 0U;
                }

                if (s_yaw_stall_ms >= GYMBA_YAW_STALL_MS)
                {
                    ++g_gymba_state.yaw_stall_count;
                    s_yaw_stall_ms  = 0U;
                    s_yaw_stall_dir = (yaw_err > 0.0f) ? 1 : -1;
                    s_yaw_state     = YAW_ST_STALL;
                    DM6006Release();
                    DM6006.targetangle = DM6006.realangle;
                    yaw_stall = true;
                }
                else
                {
                    DM6006Control();
                }
            }
        }

        /* ---- pitch：命令侧 clamp，闭环只在界内运行 ---- */
        if (pitch_fb && !s_pitch_trip)
        {
            // 角度映射：每 1ms 按摇杆归一化值累加角度步长。
            // 原速度映射（保留注释）：
            // float t = MG6012_i8.targetangle
            //         + StickNormalize(rc.rc.ch1) * g_gymba_state.pitch_rate_rad_s * GYMBA_PERIOD_S;
            float t = MG6012_i8.targetangle
                    + StickNormalize(rc.rc.ch1) * g_gymba_state.pitch_angle_step_rad;
            float f = StickNormalize(rc.rc.ch1);

            if (t > GYMBA_PITCH_LIMIT_MAX_RAD) t = GYMBA_PITCH_LIMIT_MAX_RAD;
            if (t < GYMBA_PITCH_LIMIT_MIN_RAD) t = GYMBA_PITCH_LIMIT_MIN_RAD;

            MG6012_i8.targetangle = t;
            MG6012_i8.speedPID->forfeed_param = f;
            MG6012_i8Control();
            g_gymba_state.pitch_target_d = t * RAD2DEG;
        }
        else
        {
            MG6012_i8Release();
        }

        /* ---- 调试量 ---- */
        g_gymba_state.active         = 1U;
        g_gymba_state.yaw_stall      = yaw_stall ? 1U : 0U;
        g_gymba_state.yaw_target_rad = DM6006.targetangle;
        g_gymba_state.yaw_real_rad   = DM6006.realangle;
        g_gymba_state.yaw_state      = (uint8_t)s_yaw_state;
        g_gymba_state.yaw_err_rad    = YawWrapPi(DM6006.targetangle - DM6006.realangle);
    }

    DM6006Send(CAN_Instance[GIMBAL_YAW_CAN_INDEX].tx_queue);
    MG6012_i8Send(CAN_Instance[GIMBAL_PITCH_CAN_INDEX].tx_queue);
}
