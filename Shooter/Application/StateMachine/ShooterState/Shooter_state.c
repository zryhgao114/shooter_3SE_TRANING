#include <string.h>
#include <math.h>
#include <stdbool.h>

#include "FreeRTOS.h"
#include "task.h"

#include "Shooter_state.h"
#include "system.h"
#include "Remote_Control.h"
#include "DJI3508.h"
#include "DM4310.h"

/*
 * 发射机构状态机
 *
 *   READY : 摩擦轮慢速待机（默认 2000 rpm），拨盘保持位置
 *   PUSH  : 摩擦轮从当前转速按斜坡加速到 PUSH 速度（默认 5000 rpm），
 *           到速稳定后才允许拨盘拨弹
 *   STOP/BLOCK : 释放摩擦轮和拨盘（摩擦轮堵转锁存时仅安全停机并保留 PID 状态）
 *
 * 摩擦轮堵转处置原则：
 *   - 局部停机：仅停止摩擦轮并闭锁拨弹，不触发全车 PROTECT；
 *   - 保留诊断信息：保留 fric_stall_mask / last_fric_stall_mask / fric_stall_count 及 DJI3508 speedPID 状态；
 *   - 禁止意外重启：故障锁存期间不自动解除；仅在 STOP 档(s1=UP) 下通过人工确认（双上保持 / 拨轮 / 复位标志）解除。
 *
 * 任务侧只负责按 state.shoot_state 调 Ready/Push/Block，并每 1ms 调 Run。
 */

/* 模块内部使用，不放到公共头文件 */
#define FIRE_REQUIRES_FRIC_READY 1
#define SHOOT_PI                3.14159265f

typedef struct
{
    uint32_t   last_count;
    TickType_t last_change;
} FbWatch_t;

ShooterState_t g_shooter_state;

static FbWatch_t s_fric_watch[3];
static FbWatch_t s_dial_watch;
static TickType_t s_last_enable;
static uint16_t s_dir_err_ms[3];
static uint16_t s_stall_protect_ms;
static uint16_t s_stall_wheel_ms;

static void Shoot_SyncFricStall(void)
{
    const uint8_t mask = DJI3508_GetProtectMask();
    if (mask != 0U)
    {
        if (g_shooter_state.fric_stall == 0U)
        {
            ++g_shooter_state.fric_stall_count;
        }
        g_shooter_state.fric_stall = 1U;
        g_shooter_state.fric_stall_mask |= mask;
        g_shooter_state.last_fric_stall_mask = g_shooter_state.fric_stall_mask;
    }
}

void Shoot_ClearFricStall(void)
{
    DJI3508_ClearProtect();
    g_shooter_state.fric_stall       = 0U;
    g_shooter_state.fric_stall_mask  = 0U;
    g_shooter_state.fric_fault_clear = 0U;
    s_stall_protect_ms               = 0U;
    s_stall_wheel_ms                 = 0U;
    DJI3508Release();
}

static void Shoot_CheckManualReset(void)
{
    if (g_shooter_state.fric_stall == 0U)
    {
        s_stall_protect_ms = 0U;
        s_stall_wheel_ms   = 0U;
        g_shooter_state.fric_fault_clear = 0U;
        return;
    }

    if (g_shooter_state.mode != 0U)
    {
        /* 未切回 STOP 档时禁止任何自动或意外复位 */
        s_stall_protect_ms = 0U;
        s_stall_wheel_ms   = 0U;
        g_shooter_state.fric_fault_clear = 0U;
        return;
    }

    RC_Ctrl_t rc;
    Remote_Get(&rc);

    if ((rc.online != 0U) && (rc.rc.s1 == RC_SW_UP))
    {
        if (rc.rc.s2 == RC_SW_UP)
        {
            if (s_stall_protect_ms < 60000U) ++s_stall_protect_ms;
        }
        else
        {
            s_stall_protect_ms = 0U;
        }

        if ((rc.rc.wheel >= SHOOT_STALL_WHEEL_THRESHOLD) ||
            (rc.rc.wheel <= -SHOOT_STALL_WHEEL_THRESHOLD))
        {
            if (s_stall_wheel_ms < 60000U) ++s_stall_wheel_ms;
        }
        else
        {
            s_stall_wheel_ms = 0U;
        }
    }
    else
    {
        s_stall_protect_ms = 0U;
        s_stall_wheel_ms   = 0U;
    }

    const bool s1_at_stop = (rc.online == 0U) || (rc.rc.s1 == RC_SW_UP);
    if (((g_shooter_state.fric_fault_clear != 0U) && s1_at_stop) ||
        (s_stall_protect_ms >= SHOOT_STALL_PROTECT_RESET_MS) ||
        (s_stall_wheel_ms >= SHOOT_STALL_WHEEL_RESET_MS))
    {
        Shoot_ClearFricStall();
    }
}

static bool FbAlive(FbWatch_t *w, uint32_t count, TickType_t now)
{
    if (count != w->last_count)
    {
        w->last_count = count;
        w->last_change = now;
    }
    return (w->last_count != 0U) &&
           ((TickType_t)(now - w->last_change) < pdMS_TO_TICKS(SHOOT_FB_TIMEOUT_MS));
}

static float FricRpmToRadS(float rpm)
{
    return (rpm / 60.0f) * 2.0f * SHOOT_PI / (float)DJI3508_REDUCTIONRATIO;
}

/* 把角度折算到 (-π, π]：拨盘目标会一直累加，比较“到位”时必须回绕 */
static float ShootWrapPi(float angle)
{
    const float two_pi = 6.2831853f;
    angle = fmodf(angle + 3.14159265f, two_pi);
    if (angle < 0.0f) angle += two_pi;
    return angle - 3.14159265f;
}

static bool FricReady(float target, bool fric_fb)
{
    if (target <= 0.0f || !fric_fb) return false;

    for (int i = 0; i < 3; i++)
    {
        if (fabsf(DJI3508[i].realrotationrate) < SHOOT_FRIC_READY_RATIO * target)
        {
            return false;
        }
    }
    return true;
}

void Shoot_Init(void)
{
    memset(&g_shooter_state, 0, sizeof(g_shooter_state));
    memset(s_fric_watch, 0, sizeof(s_fric_watch));
    memset(&s_dial_watch, 0, sizeof(s_dial_watch));
    memset(s_dir_err_ms, 0, sizeof(s_dir_err_ms));
    s_stall_protect_ms = 0U;
    s_stall_wheel_ms   = 0U;
    DJI3508_ClearProtect();

    s_last_enable = xTaskGetTickCount();

    DM4310Enable(CAN_Instance[DIAL_CAN_INDEX].tx_queue);
    vTaskDelay(pdMS_TO_TICKS(10));
}

/* READY：把 state.shoot_speed 写进发射结构体，摩擦轮慢速待机 */
void Shoot_Ready(void)
{
    float rpm = state.shoot_speed;

    if (rpm < 0.0f) rpm = -rpm;

    Shoot_SyncFricStall();

    if (g_shooter_state.active == 0U)
    {
        /* 接管瞬间把拨盘锚回实测，避免从 0 冲过去 */
        DM4310Release();
    }

    g_shooter_state.mode      = 1U;
    g_shooter_state.active    = 1U;
    g_shooter_state.ready_rpm = rpm;

    if ((g_shooter_state.fric_stall != 0U) || (g_shooter_state.dir_fault_mask != 0U))
    {
        g_shooter_state.fric_enabled = 0U;
        g_shooter_state.target_rad_s = 0.0f;
    }
    else
    {
        g_shooter_state.fric_enabled = 1U;
        g_shooter_state.target_rad_s = FricRpmToRadS(rpm);
    }
}

/* PUSH：写入 PUSH 速度，Run 里按斜坡加速到稳定 */
void Shoot_Push(void)
{
    float rpm = state.shoot_speed;

    if (rpm < 0.0f) rpm = -rpm;

    Shoot_SyncFricStall();

    if (g_shooter_state.active == 0U)
    {
        /* 接管瞬间把拨盘锚回实测，避免从 0 冲过去 */
        DM4310Release();
    }

    g_shooter_state.mode     = 2U;
    g_shooter_state.active   = 1U;
    g_shooter_state.push_rpm = rpm;

    if ((g_shooter_state.fric_stall != 0U) || (g_shooter_state.dir_fault_mask != 0U))
    {
        g_shooter_state.fric_enabled = 0U;
        g_shooter_state.target_rad_s = 0.0f;
    }
    else
    {
        g_shooter_state.fric_enabled = 1U;
        g_shooter_state.target_rad_s = FricRpmToRadS(rpm);
    }
}

/* STOP/BLOCK：两轴释放（摩擦轮堵转锁存时仅安全停机，保留 PID 状态） */
void Shoot_Block(void)
{
    Shoot_SyncFricStall();

    /* 只在离开 READY/PUSH 进入 STOP/BLOCK 的那一拍清一次转向自检故障位，便于 STOP 复位 */
    if (g_shooter_state.mode != 0U)
    {
        g_shooter_state.dir_fault_mask = 0U;
    }

    g_shooter_state.mode           = 0U;
    g_shooter_state.active         = 0U;
    g_shooter_state.fric_enabled   = 0U;
    g_shooter_state.target_rad_s   = 0.0f;
    g_shooter_state.firing         = 0U;
    g_shooter_state.blocked        = 0U;

    if (g_shooter_state.fric_stall != 0U)
    {
        DJI3508SafeStop();
    }
    else
    {
        DJI3508Release();
    }
    DM4310Release();
}

/* 1ms 整体运行：摩擦轮斜坡 + 拨盘拨弹 + 堵转锁存/人工复位 + 发帧 */
void Shoot_Run(void)
{
    const TickType_t now = xTaskGetTickCount();

    Shoot_SyncFricStall();
    Shoot_CheckManualReset();

    /* 逐个判活，不用 && 短路，保证三个看门狗每周期都刷新 */
    bool fric_fb = true;
    for (int i = 0; i < 3; i++)
    {
        if (!FbAlive(&s_fric_watch[i], DJI3508[i].feedback.FrameCounter, now))
        {
            fric_fb = false;
        }
    }
    const bool dial_fb = FbAlive(&s_dial_watch, DM4310.feedback.FrameCounter, now);

    if ((TickType_t)(now - s_last_enable) >= pdMS_TO_TICKS(SHOOT_DM_ENABLE_PERIOD_MS))
    {
        s_last_enable = now;
        DM4310Enable(CAN_Instance[DIAL_CAN_INDEX].tx_queue);
    }

    g_shooter_state.fric_fb_lost = fric_fb ? 0U : 1U;
    g_shooter_state.dial_fb_lost = dial_fb ? 0U : 1U;

    const bool active = (g_shooter_state.mode == 1U) || (g_shooter_state.mode == 2U);

    /* ---- 摩擦轮：堵转锁存时保持安全停机并保留 PID，正常时按斜坡逼近目标 ---- */
    if (g_shooter_state.fric_stall != 0U)
    {
        g_shooter_state.fric_enabled   = 0U;
        g_shooter_state.target_rad_s   = 0.0f;
        g_shooter_state.fric_cmd_rad_s = 0.0f;
        for (int i = 0; i < 3; i++)
        {
            s_dir_err_ms[i] = 0U;
        }
        DJI3508SafeStop();
    }
    else if (active && fric_fb)
    {
        const float goal = g_shooter_state.target_rad_s;
        const float step = SHOOT_FRIC_RAMP_RAD_S2 * SHOOT_PERIOD_S;

        if (g_shooter_state.fric_cmd_rad_s < goal - step)
        {
            g_shooter_state.fric_cmd_rad_s += step;
        }
        else if (g_shooter_state.fric_cmd_rad_s > goal + step)
        {
            g_shooter_state.fric_cmd_rad_s -= step;
        }
        else
        {
            g_shooter_state.fric_cmd_rad_s = goal;
        }

        /* 转向自检：目标为正、实测持续为负，说明该路 dir 配反 */
        for (int i = 0; i < 3; i++)
        {
            if (g_shooter_state.fric_cmd_rad_s > 2.0f &&
                DJI3508[i].realrotationrate < -0.5f)
            {
                if (s_dir_err_ms[i] < 60000U) ++s_dir_err_ms[i];
                if (s_dir_err_ms[i] >= 100U)
                {
                    g_shooter_state.dir_fault_mask |= (uint8_t)(1U << i);
                }
            }
            else
            {
                s_dir_err_ms[i] = 0U;
            }
        }

        if (g_shooter_state.dir_fault_mask != 0U)
        {
            g_shooter_state.fric_enabled   = 0U;
            g_shooter_state.fric_cmd_rad_s = 0.0f;
            DJI3508Release();
        }
        else
        {
            for (int i = 0; i < 3; i++)
            {
                DJI3508[i].targetrotationrate = g_shooter_state.fric_cmd_rad_s;
            }
            DJI3508Control();
        }
    }
    else
    {
        g_shooter_state.fric_cmd_rad_s = 0.0f;
        DJI3508Release();
    }

    /* ---- 拨盘：只有 PUSH 且摩擦轮正常到速、上一格到位才拨 ---- */
    bool firing  = false;
    bool blocked = false;

    if (active && dial_fb)
    {
        bool fric_ok = true;
#if FIRE_REQUIRES_FRIC_READY
        fric_ok = (g_shooter_state.mode == 2U) &&
                  (g_shooter_state.fric_enabled != 0U) &&
                  (g_shooter_state.fric_stall == 0U) &&
                  FricReady(g_shooter_state.target_rad_s, fric_fb);
#else
        fric_ok = (g_shooter_state.mode == 2U) &&
                  (g_shooter_state.fric_enabled != 0U) &&
                  (g_shooter_state.fric_stall == 0U);
#endif

        const bool settled =
            fabsf(ShootWrapPi(DM4310.targetangle - DM4310.realangle)) <
            SHOOT_STIR_MAX_PENDING_RAD;

        if ((g_shooter_state.mode == 2U) && fric_ok && settled)
        {
            DM4310.targetangle += (float)SHOOT_STIR_STEP_SIGN * SHOOT_STIR_STEP_RAD;
            firing = true;
            ++g_shooter_state.stir_steps;
        }
        else if ((g_shooter_state.mode == 2U) && !fric_ok)
        {
            blocked = true;
        }

        DM4310Control();
    }
    else
    {
        DM4310Release();
    }

    g_shooter_state.active   = active ? 1U : 0U;
    g_shooter_state.firing   = firing ? 1U : 0U;
    g_shooter_state.blocked  = blocked ? 1U : 0U;

    DJI3508Send(CAN_Instance[SHOOTER_FRIC_CAN_INDEX].tx_queue);
    DM4310Send(CAN_Instance[DIAL_CAN_INDEX].tx_queue);
}
