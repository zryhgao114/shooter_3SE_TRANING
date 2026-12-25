#include <string.h>
#include <math.h>
#include <stdbool.h>

#include "FreeRTOS.h"
#include "task.h"

#include "Shooter_state.h"
#include "system.h"
#include "DJI3508.h"
#include "DM4310.h"
#include "safety.h"

/*
 * 发射机构状态机
 *
 *   READY : 摩擦轮慢速待机，拨盘释放（不保持也不步进）
 *   PUSH  : 摩擦轮斜坡加速到 PUSH 速度；拨盘按周期推弹：
 *           大角度 -> 停 SHOOT_STIR_GAP_MS(1s) -> 小角度 -> 停 SHOOT_STIR_CYCLE_GAP_MS(3s) -> 循环
 *   LOAD  : 摩擦轮释放，保持该档位时拨盘按 SHOOT_LOAD_SPEED_RAD_S 持续匀速向上推
 *           （S1=1 上，S2=3 下，云台 FINE），离开档位即停
 *   STOP/BLOCK : 释放摩擦轮和拨盘
 *
 * 任务侧只负责按 state.shoot_state 调 Ready/Push/Load/Block，并每 1ms 调 Run。
 */

/* 模块内部使用，不放到公共头文件
 * 0：PUSH 状态只要求拨盘反馈有效，就按大/小角度交替一格一格拨（当前需求）
 * 1：还要等三轮实际转速到目标 95% 才允许拨弹（带弹测试建议改回 1） */
#define FIRE_REQUIRES_FRIC_READY 0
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
/* 拨盘是位置速度模式：PUSH/LOAD 才发使能+位置速度帧，其余状态发失能帧 */
static bool s_dial_enabled;
static bool s_dial_ctrl_valid;
typedef enum
{
    STIR_IDLE = 0U,        /* 尚未发本周期的大角度 */
    STIR_LARGE,            /* 正在走大角度（可能拆成多个子步） */
    STIR_GAP_LARGE_SMALL,  /* 大角度到位后停 SHOOT_STIR_GAP_MS */
    STIR_SMALL,            /* 正在走小角度 */
    STIR_GAP_CYCLE         /* 小角度到位后停 SHOOT_STIR_CYCLE_GAP_MS */
} StirPhase_t;

static StirPhase_t s_stir_phase;
static float s_stir_remaining_rad;     /* 当前这一格还剩多少角度没发 */
static TickType_t s_stir_resume_tick;  /* 停顿结束、开始下一格的时间 */
/* PROTECT 制动回差状态：每轮独立，避免零速附近反复满幅反接造成颤动 */
static bool s_fric_brake_active[3];

static void Shoot_ResetStirCycle(void)
{
    s_stir_phase = STIR_IDLE;
    s_stir_remaining_rad = 0.0f;
    s_stir_resume_tick = 0U;
}

static bool FbAlive(FbWatch_t *w, motor_t *mot, TickType_t now)
{
    const uint32_t count = mot->feedback.FrameCounter;

    if (count == 0U)
    {
        /* FrameCounter==0：电机断电重启/未收到反馈，清掉该电机旧的角度与目标 */
        Motor_ResetRuntime(mot);
        w->last_count = 0U;
        return false;
    }

    if (count != w->last_count)
    {
        w->last_count = count;
        w->last_change = now;
    }
    if ((TickType_t)(now - w->last_change) < pdMS_TO_TICKS(SHOOT_FB_TIMEOUT_MS))
    {
        return true;
    }

    /* 反馈超时：把该电机 FrameCounter 清 0；下一轮起走上面的清零/重同步流程 */
    Motor_ResetRuntime(mot);
    w->last_count = 0U;
    return false;
}

static float FricRpmToRadS(float rpm)
{
    return (rpm / 60.0f) * 2.0f * SHOOT_PI / (float)DJI3508_REDUCTIONRATIO;
}

#if FIRE_REQUIRES_FRIC_READY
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
#endif

void Shoot_Init(void)
{
    memset(&g_shooter_state, 0, sizeof(g_shooter_state));
    memset(s_fric_watch, 0, sizeof(s_fric_watch));
    memset(&s_dial_watch, 0, sizeof(s_dial_watch));

    s_last_enable = xTaskGetTickCount();
    s_dial_enabled = false;
    s_dial_ctrl_valid = false;
    memset(s_fric_brake_active, 0, sizeof(s_fric_brake_active));
    Shoot_ResetStirCycle();

    vTaskDelay(pdMS_TO_TICKS(10));
}

/* READY：把 state.shoot_speed 写进发射结构体，摩擦轮慢速待机 */
void Shoot_Ready(void)
{
    float rpm = state.shoot_speed;

    if (rpm < 0.0f) rpm = -rpm;

    if (g_shooter_state.mode != 1U)
    {
        /* 接管瞬间把拨盘锚回实测，避免从 0 冲过去 */
        DM4310Release();
        s_dial_ctrl_valid = false;
        Shoot_ResetStirCycle();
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

    if (g_shooter_state.mode != 2U)
    {
        /* 接管瞬间把拨盘锚回实测，避免从 0 冲过去 */
        DM4310Release();
        s_dial_ctrl_valid = false;
        Shoot_ResetStirCycle();
    }

    g_shooter_state.mode         = 2U;
    g_shooter_state.active       = 1U;
    g_shooter_state.fric_enabled = 1U;
    g_shooter_state.push_rpm     = rpm;
    g_shooter_state.target_rad_s = FricRpmToRadS(rpm);
}

/*
 * LOAD（S1 上=1，S2 下=3，云台 FINE）：
 * 摩擦轮释放；拨盘使能后按 SHOOT_LOAD_SPEED_RAD_S 持续匀速向上推，离开 LOAD 即释放。
 */
void Shoot_Load(void)
{
    if (g_shooter_state.mode != 3U)
    {
        DM4310Release();
        s_dial_ctrl_valid = false;
        g_shooter_state.load_running = 0U;
        g_shooter_state.load_done = 0U;
        Shoot_ResetStirCycle();
    }

    g_shooter_state.mode         = 3U;
    g_shooter_state.active       = 1U;
    g_shooter_state.fric_enabled = 0U;
    g_shooter_state.target_rad_s = 0.0f;
    g_shooter_state.blocked      = 0U;
}

/* STOP/BLOCK：两轴释放 */
void Shoot_Block(void)
{
    /* 只在离开 READY/PUSH 进入 STOP/BLOCK 的那一拍清一次故障位，便于 STOP 复位 */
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

    DJI3508Release();
    DM4310Release();
    s_dial_ctrl_valid = false;
    g_shooter_state.load_running = 0U;
    g_shooter_state.load_done = 0U;
    Shoot_ResetStirCycle();
}

/*
 * PROTECT / Safety 停止下的摩擦轮受控制动：
 * 高速给满幅反向电流（钳位 MAX），低速按 |速度|×KP 线性收回并以 MAX 限幅。
 * 之前低速也硬切 ±16000 会在 0 rad/s 附近反复满幅反接，形成正负交替的力矩脉冲，
 * 电机看起来没转但抖动/发麻；加 START/STOP 回差后，停稳后不会在零速附近来回触发。
 * 低于 STOP 速度后电流归零（自由滑行到静止），所以“输出为零”不代表已经停转，
 * 进入制动的依据始终是实测转速。
 * 制动方向在电流坐标系里取：C620 反馈保持原始符号，正电流对应正转速，
 * 所以制动电流与实测转速反号，与 dir 无关（dir 只用于速度环的机构坐标换算）。
 * 反馈丢失时 FbAlive 已把转速清零，这里不会盲目给制动电流。
 */
static void Shoot_FricEmergencyBrake(void)
{
    for (int i = 0; i < 3; i++)
    {
        float speed = DJI3508[i].realrotationrate;
        float abs_speed = fabsf(speed);
        DJI3508[i].targetrotationrate = 0.0f;
        if (DJI3508[i].speedPID != NULL) PID_Reset(DJI3508[i].speedPID);

        if (!s_fric_brake_active[i])
        {
            if (abs_speed > SHOOT_FRIC_PROTECT_START_RAD_S)
            {
                s_fric_brake_active[i] = true;
            }
        }
        else if (abs_speed <= SHOOT_FRIC_PROTECT_STOP_RAD_S)
        {
            s_fric_brake_active[i] = false;
        }

        if (s_fric_brake_active[i])
        {
            float brake = abs_speed * SHOOT_FRIC_PROTECT_BRAKE_KP;
            if (brake > SHOOT_FRIC_PROTECT_BRAKE_CURRENT_MAX)
                brake = SHOOT_FRIC_PROTECT_BRAKE_CURRENT_MAX;
            DJI3508[i].out = (speed > 0.0f) ? -brake : brake;
        }
        else
        {
            DJI3508[i].out = 0.0f;
        }
    }
}

/* 1ms 整体运行：摩擦轮斜坡 + 拨盘拨弹 + 发帧 */
void Shoot_Run(void)
{
    const TickType_t now = xTaskGetTickCount();
    /* 直接查询 Safety，而不只看 state.rc_state：DecisionTask 刚锁存的故障
     * 不会因为本任务先于 StateUpdate 运行而漏掉一个周期 */
    const bool safety_stop = (state.rc_state == PROTECT) || Safety_ShooterStopRequired();

    if (!safety_stop)
    {
        for (int i = 0; i < 3; i++) s_fric_brake_active[i] = false;
    }

    /* 逐个判活，不用 && 短路，保证三个看门狗每周期都刷新 */
    bool fric_fb = true;
    for (int i = 0; i < 3; i++)
    {
        if (!FbAlive(&s_fric_watch[i], &DJI3508[i], now))
        {
            fric_fb = false;
        }
    }
    const bool dial_fb = FbAlive(&s_dial_watch, &DM4310, now);
    const bool push_mode = (g_shooter_state.mode == 2U);
    const bool load_mode = (g_shooter_state.mode == 3U);
    const bool dial_run = push_mode || load_mode;
    if (!load_mode)
    {
        g_shooter_state.load_running = 0U;
        g_shooter_state.load_done = 0U;
    }

    /*
     * DM4310 位置速度模式：失能后重新进入 PUSH/LOAD 要先发使能帧，
     * 运行中每 500ms 补发使能（不影响已经使能的电机）。
     */
    bool dial_enable_queued = false;
    if (!dial_run || safety_stop)
    {
        s_dial_enabled = false;
    }
    else if (!s_dial_enabled ||
             (TickType_t)(now - s_last_enable) >= pdMS_TO_TICKS(SHOOT_DM_ENABLE_PERIOD_MS))
    {
        s_last_enable = now;
        DM4310Enable(CAN_Instance[DIAL_CAN_INDEX].tx_queue);
        s_dial_enabled = true;
        dial_enable_queued = true;
    }

    g_shooter_state.fric_fb_lost = fric_fb ? 0U : 1U;
    g_shooter_state.dial_fb_lost = dial_fb ? 0U : 1U;

    /* PROTECT / Safety 停止：三路摩擦轮按实测转速受控制动，拨盘发失能帧，
     * 不再进入正常发射逻辑；PID 每周期清零，恢复后从 0 重新斜坡 */
    if (safety_stop)
    {
        g_shooter_state.active = 0U;
        g_shooter_state.firing = 0U;
        g_shooter_state.blocked = 0U;
        g_shooter_state.fric_enabled = 0U;
        g_shooter_state.fric_cmd_rad_s = 0.0f;
        s_dial_enabled = false;
        s_dial_ctrl_valid = false;
        g_shooter_state.load_running = 0U;
        g_shooter_state.load_done = 0U;
        Shoot_ResetStirCycle();

        Shoot_FricEmergencyBrake();
        DM4310Release();
        DJI3508Send(CAN_Instance[SHOOTER_FRIC_CAN_INDEX].tx_queue);
        DM4310Send(CAN_Instance[DIAL_CAN_INDEX].tx_queue);
        return;
    }

    const bool fric_run = (g_shooter_state.mode == 1U) || (g_shooter_state.mode == 2U);
    const bool active = fric_run || load_mode;

    /* ---- 摩擦轮：按斜坡逼近当前档位目标 ---- */
    if (fric_run && fric_fb)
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

        /*
         * 不再用反馈符号自动置 dir_fault_mask 并切断三轮：
         * 三轮换向统一由 SHOOTER_FRIC_DIRECTION 的电流极性处理，避免符号约定差异
         * 把正常转动的三轮误判成“方向故障”后锁死（PUSH 一直不转）。
         */
        g_shooter_state.dir_fault_mask = 0U;
        g_shooter_state.fric_enabled   = 1U;
        for (int i = 0; i < 3; i++)
        {
            DJI3508[i].targetrotationrate = g_shooter_state.fric_cmd_rad_s;
        }
        DJI3508Control();
    }
    else
    {
        g_shooter_state.fric_cmd_rad_s = 0.0f;
        g_shooter_state.fric_enabled = 0U;
        DJI3508Release();
    }

    /*
     * ---- 拨盘：只有 PUSH/LOAD 才使能并下发位置速度帧；READY/STOP/BLOCK 一律发失能帧 ----
     * PUSH 内也要等摩擦轮到速、上一格到位才下发下一格。
     * 位置速度模式下失能帧才是真正不出力；只发零位置 float 会让电机顶住 0 位。
     */
    bool firing  = false;
    bool blocked = false;
    bool dial_txframe = true;

    if (!dial_run)
    {
        DM4310Release();
        s_dial_ctrl_valid = false;
    }
    else if (!dial_fb)
    {
        /* PUSH/LOAD 但还没拿到拨盘反馈：持续发使能帧请求反馈，暂时不下发位置指令 */
        if (!dial_enable_queued)
        {
            DM4310Enable(CAN_Instance[DIAL_CAN_INDEX].tx_queue);
            s_last_enable = now;
        }
        dial_txframe = false;
        /* 反馈掉线时该电机运行期数据已在 FbAlive 里清零，恢复后重新锚定当前实测角 */
        s_dial_ctrl_valid = false;
        Shoot_ResetStirCycle();
        if (load_mode)
        {
            g_shooter_state.load_running = 0U;
            g_shooter_state.load_done = 0U;
        }
    }
    else if (load_mode)
    {
        if (!s_dial_ctrl_valid)
        {
            /* 进入 LOAD 第一次拿到反馈：锚当前位置 */
            DM4310.targetangle = DM4310.realangle;
            if (DM4310.positionPID != NULL) PID_Reset(DM4310.positionPID);
            if (DM4310.speedPID != NULL) PID_Reset(DM4310.speedPID);
            s_dial_ctrl_valid = true;
        }

        /* 卡弹时目标只领先实测一小段，不无限累加，卡弹解除后不会猛冲 */
        const bool running =
            fabsf(DM4310WrapPosition(DM4310.targetangle - DM4310.realangle)) <
            SHOOT_STIR_MAX_PENDING_RAD;
        if (running)
        {
            /* 位置速度模式：每 1ms 累加一点目标角，等效拨盘以固定低速匀速转动 */
            float next = DM4310.targetangle +
                         (float)SHOOT_LOAD_DIRECTION_SIGN * SHOOT_LOAD_SPEED_RAD_S * SHOOT_PERIOD_S;
            DM4310.targetangle = DM4310WrapPosition(next);
        }
        g_shooter_state.load_running = running ? 1U : 0U;
        g_shooter_state.load_done = 0U;

        DM4310Control();
    }
    else if (dial_fb) /* PUSH：大角度 -> 停1s -> 小角度 -> 停3s，循环 */
    {
        if (!s_dial_ctrl_valid)
        {
            /* 首次拿到有效反馈时锚回实测，避免刚使能就冲向旧目标 */
            DM4310.targetangle = DM4310.realangle;
            if (DM4310.positionPID != NULL) PID_Reset(DM4310.positionPID);
            if (DM4310.speedPID != NULL) PID_Reset(DM4310.speedPID);
            Shoot_ResetStirCycle();
            s_dial_ctrl_valid = true;
        }

        bool fric_ok = true;
#if FIRE_REQUIRES_FRIC_READY
        fric_ok = (g_shooter_state.fric_enabled != 0U) &&
                  FricReady(g_shooter_state.target_rad_s, fric_fb);
#else
        fric_ok = true;
#endif

        const bool settled =
            fabsf(DM4310WrapPosition(DM4310.targetangle - DM4310.realangle)) <
            SHOOT_STIR_MAX_PENDING_RAD;

        if (fric_ok && settled)
        {
            switch (s_stir_phase)
            {
            case STIR_IDLE:
                /* 周期开始：先走大角度 */
                s_stir_remaining_rad = SHOOT_STIR_STEP_LARGE_RAD;
                s_stir_phase = STIR_LARGE;
                ++g_shooter_state.stir_steps;
                break;

            case STIR_LARGE:
                if (s_stir_remaining_rad <= 0.0001f)
                {
                    /* 大角度到位：停 1s 再走小角度 */
                    s_stir_phase = STIR_GAP_LARGE_SMALL;
                    s_stir_resume_tick = now + pdMS_TO_TICKS(SHOOT_STIR_GAP_MS);
                }
                break;

            case STIR_GAP_LARGE_SMALL:
                if ((int32_t)(now - s_stir_resume_tick) >= 0)
                {
                    s_stir_remaining_rad = SHOOT_STIR_STEP_SMALL_RAD;
                    s_stir_phase = STIR_SMALL;
                    ++g_shooter_state.stir_steps;
                }
                break;

            case STIR_SMALL:
                if (s_stir_remaining_rad <= 0.0001f)
                {
                    /* 小角度到位：一个周期结束，停 3s */
                    s_stir_phase = STIR_GAP_CYCLE;
                    s_stir_resume_tick = now + pdMS_TO_TICKS(SHOOT_STIR_CYCLE_GAP_MS);
                }
                break;

            case STIR_GAP_CYCLE:
            default:
                if ((int32_t)(now - s_stir_resume_tick) >= 0)
                {
                    /* 周期停顿结束：下一周期重新从大角度开始 */
                    s_stir_remaining_rad = SHOOT_STIR_STEP_LARGE_RAD;
                    s_stir_phase = STIR_LARGE;
                    ++g_shooter_state.stir_steps;
                }
                break;
            }

            if ((s_stir_phase == STIR_LARGE || s_stir_phase == STIR_SMALL) &&
                s_stir_remaining_rad > 0.0001f)
            {
                float chunk = s_stir_remaining_rad;
                if (chunk > SHOOT_STIR_SUBSTEP_MAX_RAD) chunk = SHOOT_STIR_SUBSTEP_MAX_RAD;
                DM4310.targetangle = DM4310WrapPosition(
                    DM4310.targetangle + (float)SHOOT_STIR_STEP_SIGN * chunk);
                s_stir_remaining_rad -= chunk;
                if (s_stir_remaining_rad < 0.0001f) s_stir_remaining_rad = 0.0f;
                firing = true;
            }
        }
        else if (!fric_ok)
        {
            blocked = true;
        }

        DM4310Control();
    }

    g_shooter_state.active   = active ? 1U : 0U;
    g_shooter_state.firing   = firing ? 1U : 0U;
    g_shooter_state.blocked  = blocked ? 1U : 0U;

    DJI3508Send(CAN_Instance[SHOOTER_FRIC_CAN_INDEX].tx_queue);
    if (dial_txframe)
    {
        DM4310Send(CAN_Instance[DIAL_CAN_INDEX].tx_queue);
    }
}
