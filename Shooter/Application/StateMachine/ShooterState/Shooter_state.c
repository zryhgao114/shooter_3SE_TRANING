#include <string.h>
#include <math.h>
#include <stdbool.h>

#include "FreeRTOS.h"
#include "task.h"

#include "Shooter_state.h"
#include "system.h"
#include "DJI3508.h"
#include "DM4310.h"

/*
 * 发射机构状态机
 *
 *   READY : 摩擦轮慢速待机（默认 1500 rpm），拨盘保持位置
 *   PUSH  : 摩擦轮从当前转速按斜坡加速到 PUSH 速度（默认 4300 rpm），
 *           到速稳定后才允许拨盘拨弹
 *   STOP/BLOCK : 释放摩擦轮和拨盘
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
        if (DJI3508[i].realrotationrate < SHOOT_FRIC_READY_RATIO * target ||
            DJI3508[i].protect != 0U)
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

    s_last_enable = xTaskGetTickCount();

    DM4310Enable(CAN_Instance[DIAL_CAN_INDEX].tx_queue);
    vTaskDelay(pdMS_TO_TICKS(10));
}

/* READY：把 state.shoot_speed 写进发射结构体，摩擦轮慢速待机 */
void Shoot_Ready(void)
{
    float rpm = state.shoot_speed;

    if (rpm < 0.0f) rpm = -rpm;

    if (g_shooter_state.active == 0U)
    {
        /* 接管瞬间把拨盘锚回实测，避免从 0 冲过去 */
        DM4310Release();
    }

    g_shooter_state.mode         = 1U;
    g_shooter_state.active       = 1U;
    g_shooter_state.fric_enabled = 1U;
    g_shooter_state.ready_rpm    = rpm;
    g_shooter_state.target_rad_s = FricRpmToRadS(rpm);
}

/* PUSH：写入 PUSH 速度，Run 里按斜坡加速到稳定 */
void Shoot_Push(void)
{
    float rpm = state.shoot_speed;

    if (rpm < 0.0f) rpm = -rpm;

    if (g_shooter_state.active == 0U)
    {
        /* 接管瞬间把拨盘锚回实测，避免从 0 冲过去 */
        DM4310Release();
    }

    g_shooter_state.mode         = 2U;
    g_shooter_state.active       = 1U;
    g_shooter_state.fric_enabled = 1U;
    g_shooter_state.push_rpm     = rpm;
    g_shooter_state.target_rad_s = FricRpmToRadS(rpm);
}

/* STOP/BLOCK：两轴释放 */
void Shoot_Block(void)
{
    /* 只在离开 READY/PUSH 进入 STOP/BLOCK 的那一拍清一次故障位，便于 STOP 复位 */
    if (g_shooter_state.mode != 0U)
    {
        g_shooter_state.dir_fault_mask = 0U;
        memset(s_dir_err_ms, 0, sizeof(s_dir_err_ms));
    }

    g_shooter_state.mode           = 0U;
    g_shooter_state.active         = 0U;
    g_shooter_state.fric_enabled   = 0U;
    g_shooter_state.target_rad_s   = 0.0f;
    g_shooter_state.firing         = 0U;
    g_shooter_state.blocked        = 0U;

    DJI3508Release();
    DM4310Release();
}

/* 1ms 整体运行：摩擦轮斜坡 + 拨盘拨弹 + 发帧 */
void Shoot_Run(void)
{
    const TickType_t now = xTaskGetTickCount();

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

    /* ---- 摩擦轮：按斜坡逼近当前档位目标 ---- */
    if (active && fric_fb)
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

    /* ---- 拨盘：只有 PUSH 且摩擦轮到速、上一格到位才拨 ---- */
    bool firing  = false;
    bool blocked = false;

    if (active && dial_fb && DM4310.protect == 0U)
    {
        bool fric_ok = true;
#if FIRE_REQUIRES_FRIC_READY
        fric_ok = (g_shooter_state.mode == 2U) &&
                  (g_shooter_state.fric_enabled != 0U) &&
                  FricReady(g_shooter_state.target_rad_s, fric_fb);
#else
        fric_ok = (g_shooter_state.mode == 2U);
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
