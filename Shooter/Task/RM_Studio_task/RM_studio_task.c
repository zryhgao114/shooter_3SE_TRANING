#include <stddef.h>
#include <stdint.h>

#include "RM_studio_task.h"
#include "RM_Studio.h"
#include "cmsis_os.h"
#include "main.h"
#include "usart.h"
#include "Remote_Control.h"
#include "DM6006.h"
#include "DM4310.h"
#include "DJI3508.h"
#include "DM4310_pitch.h"
#include "statemachine.h"
#include "Data_Collect.h"

/*
 * RM Studio MCU integration for this firmware.
 *
 * 注意：
 * 1. RM_StudioBoardInit() 在 TaskInit() 中 MotorInit()/Remote_Init()/StateInit()
 *    之后调用，必须保持这个顺序；否则 PID 指针或档位默认值还没有初始化。
 * 2. UART10（PE3 TX / PE2 RX）和 UART7（PE8 TX / PE7 RX）都可作 RM Studio
 *    调试/监控口（均 921600 8N1），同一时间只有一个口在用，见下方双口说明。
 *    RM_Studio_PushRx() 在 HAL_UART_RxCpltCallback() 里喂数据。当前工程没有其他 UART 使用
 *    HAL_UART_RxCpltCallback()（遥控器 UART5 走 DMA + IDLE 回调）。
 * 3. 若以后把 UART5/其他串口也改成 Receive_IT，需要在本回调里补分支。
 *
 * 辨识用信号命名约定：
 *   xxx.Angle    实际角度（rad）
 *   xxx.Target   目标角度（rad）
 *   xxx.Rate     实际角速度（rad/s）
 *   xxx.PosOut   位置环 PID 输出（速度指令，rad/s）
 *   xxx.SpeedOut 速度环 PID 输出（力矩/电流指令）
 *   xxx.Error    对应环的误差
 * 位置环对象：u = PosOut，y = Angle
 * 速度环对象：u = SpeedOut，y = Rate
 */

#define RM_STUDIO_REG(expr)                          \
    do {                                             \
        if (!(expr)) {                               \
            ++g_rm_studio_register_failures;         \
        }                                            \
    } while (0)

volatile uint32_t g_rm_studio_register_failures = 0U;

#if COLLECET_FLAG == 0
/* 摩擦轮没有位置环，只有速度环；三个轮子的监控量必须用不同名字。 */
static const char *const kShooterWatchNames[3][4] = {
    {"Fric1.TargetSpeed", "Fric1.Speed", "Fric1.Error", "Fric1.SpeedOut"},
    {"Fric2.TargetSpeed", "Fric2.Speed", "Fric2.Error", "Fric2.SpeedOut"},
    {"Fric3.TargetSpeed", "Fric3.Speed", "Fric3.Error", "Fric3.SpeedOut"},
};

static const char *const kShooterFilterNames[3] = {
    "Fric1.Filter_Param",
    "Fric2.Filter_Param",
    "Fric3.Filter_Param",
};
#endif

/* ---------------- 双调试口：UART10 + UART7 ----------------
 * 两个口都逐字节中断接收，但 RM Studio 只有一个协议会话和一个接收环形缓冲，
 * 两路字节混在一起会把帧拼坏。因此同一时间只认一个"活动口"：
 *   - 活动口收到的字节直接送进 RM Studio；
 *   - 另一个口只有在活动口已静默 RM_STUDIO_PORT_SWITCH_IDLE_MS 后收到数据，
 *     才会接管成为新的活动口，否则其字节被丢弃；
 *   - 应答和监控数据都只从活动口发出。
 * 上位机换口连接时，旧口停止发送后超过该时间，新口即可自动接管。 */
#define RM_STUDIO_PORT_COUNT 2U
#ifndef RM_STUDIO_PORT_SWITCH_IDLE_MS
#define RM_STUDIO_PORT_SWITCH_IDLE_MS 200U
#endif

static UART_HandleTypeDef *const s_rm_studio_ports[RM_STUDIO_PORT_COUNT] = {
    &huart10,
    &huart7,
};
static uint8_t s_rm_studio_rx_byte[RM_STUDIO_PORT_COUNT] = {0U};
static volatile uint32_t s_rm_studio_last_rx_ms[RM_STUDIO_PORT_COUNT] = {0U};
static volatile uint8_t s_rm_studio_active_port = 0U;

static void RM_StudioStartUartRx(void)
{
    for (uint8_t i = 0U; i < RM_STUDIO_PORT_COUNT; ++i)
    {
        if (s_rm_studio_ports[i]->RxState == HAL_UART_STATE_READY)
        {
            (void)HAL_UART_Receive_IT(s_rm_studio_ports[i],
                                      &s_rm_studio_rx_byte[i], 1U);
        }
    }
}

static bool RM_StudioUartWrite(const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0U)
    {
        return false;
    }
    UART_HandleTypeDef *port = s_rm_studio_ports[s_rm_studio_active_port];
    return HAL_UART_Transmit(port, (uint8_t *)data, len,
                             RM_STUDIO_UART_TX_TIMEOUT_MS) == HAL_OK;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    for (uint8_t i = 0U; i < RM_STUDIO_PORT_COUNT; ++i)
    {
        if (huart != s_rm_studio_ports[i])
        {
            continue;
        }

        const uint32_t now = HAL_GetTick();
        const uint8_t active = s_rm_studio_active_port;
        if (i == active ||
            (uint32_t)(now - s_rm_studio_last_rx_ms[active]) >=
                RM_STUDIO_PORT_SWITCH_IDLE_MS)
        {
            s_rm_studio_active_port = i;
            s_rm_studio_last_rx_ms[i] = now;
            RM_Studio_PushRx(&s_rm_studio_rx_byte[i], 1U);
        }
        (void)HAL_UART_Receive_IT(huart, &s_rm_studio_rx_byte[i], 1U);
        return;
    }
}

/* ---------------- DWT 微秒时基 ----------------
 * CYCCNT 是 32 位周期计数器（480MHz 下约 8.9s 回绕），这里累加为 64 位
 * 周期总数再换算成微秒，32 位微秒值仍按 ~71.6min 回绕，符合库的预期。
 * 必须在任务循环里周期调用 RM_StudioNowUs() 以跨过 CYCCNT 回绕；
 * RM_StudioTask() 已每个 1ms 调用一次。
 */
static uint32_t s_dwt_last_cycle = 0U;
static uint64_t s_dwt_total_cycles = 0ULL;
static uint32_t s_cycles_per_us = 0U;
static uint8_t s_timebase_ready = 0U;

static void RM_StudioInitTimebase(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    s_cycles_per_us = SystemCoreClock / 1000000U;
    if (s_cycles_per_us == 0U)
    {
        s_cycles_per_us = 1U;
    }
    s_dwt_last_cycle = DWT->CYCCNT;
    s_dwt_total_cycles = 0ULL;
    s_timebase_ready = 1U;
}

static uint32_t RM_StudioNowMs(void)
{
    return HAL_GetTick();
}

static uint32_t RM_StudioNowUs(void)
{
    if (s_timebase_ready == 0U)
    {
        return 0U;
    }

    /* 该回调以后也可能被 Trace 探针从其他任务/中断调用，
     * 因此和任务循环里的更新用临界区保护。 */
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const uint32_t now = DWT->CYCCNT;
    s_dwt_total_cycles += (uint32_t)(now - s_dwt_last_cycle);
    s_dwt_last_cycle = now;
    const uint32_t now_us =
        (uint32_t)(s_dwt_total_cycles / s_cycles_per_us);
    __set_PRIMASK(primask);
    return now_us;
}

/* RM Studio 写策略使用的安全状态映射。
 * 只有云台真正进入 ROUGH/FINE 运行时才返回 RUNNING（此时 SafeOnly 参数不可写）；
 * 掉线/保护/未解锁/拨杆中位都按 SAFE 处理，方便台架无遥控器时调参。
 * 本工程没有单独的故障态（RC double-up 保护或电机保护时状态机已释放电机，
 * 因而也属于可安全调参的状态）。 */
static RM_StudioVehicleState RM_StudioVehicleStateHook(void)
{
    if (rc_ctrl.online == 0U || rc_ctrl.protect != 0U ||
        rc_ctrl.armed == 0U)
    {
        return RM_STUDIO_VEHICLE_SAFE;
    }
    if (state.rc_state == ROUGH || state.rc_state == FINE)
    {
        return RM_STUDIO_VEHICLE_RUNNING;
    }
    return RM_STUDIO_VEHICLE_SAFE;
}

#if COLLECET_FLAG == 0
/* ======================= Yaw 对象（DM6006） ======================= */
static void RM_StudioRegisterYawBlock(void)
{
    if (DM6006.positionPID != NULL)
    {
        /* 位置环对象：u=Yaw.PosOut(rad/s) -> y=Yaw.Angle(rad) */
        RM_STUDIO_REG(RM_StudioRegister_Yaw(&DM6006.targetangle,
                                            &DM6006.realangle,
                                            &DM6006.positionPID->error));
        RM_STUDIO_REG(RM_StudioRegisterWatchF32(
            "Gimbal", "Yaw.PosOut", &DM6006.positionPID->output,
            "rad/s", 100, 500));
        RM_STUDIO_REG(RM_StudioRegisterYawParams_Position(
            &DM6006.positionPID->kp, &DM6006.positionPID->ki,
            &DM6006.positionPID->kd, RM_STUDIO_WRITE_LIVE));

        /* Yaw 微分滤波器参数 */
        RM_STUDIO_REG(RM_StudioRegisterParamF32(
            "Gimbal", "Yaw_Pos.Filter_Param", &DM6006.positionPID->filter_param,
            0.0f, 1.0f, 0.1f, 0.5f, RM_STUDIO_WRITE_LIVE));
    }
    else
    {
        ++g_rm_studio_register_failures;
    }

    if (DM6006.speedPID != NULL)
    {
        /* 速度环对象：u=Yaw.SpeedOut(N*m) -> y=Yaw.Rate(rad/s) */
        RM_STUDIO_REG(RM_StudioRegisterWatchF32(
            "Gimbal", "Yaw.SpeedOut", &DM6006.speedPID->output,
            "N*m", 100, 500));
        RM_STUDIO_REG(RM_StudioRegisterYawParams_Speed(
            &DM6006.speedPID->kp, &DM6006.speedPID->ki,
            &DM6006.speedPID->kd, RM_STUDIO_WRITE_LIVE));

        /* Yaw 微分滤波器参数 */
        RM_STUDIO_REG(RM_StudioRegisterParamF32(
            "Gimbal", "Yaw_Speed.Filter_Param", &DM6006.speedPID->filter_param,
            0.0f, 1.0f, 0.1f, 0.5f, RM_STUDIO_WRITE_LIVE));

        /* 当前档位 Yaw 速度环前馈值（满杆附加输出，N*m）。 */
        RM_STUDIO_REG(RM_StudioRegisterWatchF32(
            "Gimbal", "YawFeedForward", &DM6006.speedPID->forfeed,
            "N*m", 100, 500));
        RM_STUDIO_REG(RM_StudioRegisterWatchF32(
            "Gimbal", "YawFeedForwardInput", &DM6006.speedPID->forfeed_param,
            "", 100, 500));
    }
    else
    {
        ++g_rm_studio_register_failures;
    }

    RM_STUDIO_REG(RM_StudioRegisterWatchF32(
        "Gimbal", "Yaw.Rate", &DM6006.realrotationrate,
        "rad/s", 100, 500));
    /* 原速度映射 Watch（保留注释，已改用角度步长映射）：
    RM_STUDIO_REG(RM_StudioRegisterWatchF32(
        "State", "YawSpeedSetpoint", &state.gymba_yaw_speed,
        "rad/s", 100, 500));
    */
    RM_STUDIO_REG(RM_StudioRegisterWatchF32(
        "State", "YawAngleSetpoint", &state.gymba_yaw_angle_step,
        "rad/1ms", 100, 500));

    /* 原 Yaw 档位速度设置（保留注释，已改用角度步长映射）：
    RM_STUDIO_REG(RM_StudioRegisterParamF32(
        "Gimbal", "RoughYawSpeed", &state.rough_yaw_speed,
        0.0f, 10.0f, 0.1f, 0.5f, RM_STUDIO_WRITE_SAFE_ONLY));
    RM_STUDIO_REG(RM_StudioRegisterParamF32(
        "Gimbal", "FineYawSpeed", &state.fine_yaw_speed,
        0.0f, 10.0f, 0.1f, 0.5f, RM_STUDIO_WRITE_SAFE_ONLY));
    */

    /* Yaw 档位角度步长设置（SAFE_ONLY）；单位 rad/1ms。 */
    RM_STUDIO_REG(RM_StudioRegisterParamF32(
        "Gimbal", "RoughYawAngle", &state.rough_yaw_angle_step,
        0.0f, 0.01f, 0.0001f, 0.001f, RM_STUDIO_WRITE_SAFE_ONLY));
    RM_STUDIO_REG(RM_StudioRegisterParamF32(
        "Gimbal", "FineYawAngle", &state.fine_yaw_angle_step,
        0.0f, 0.01f, 0.0001f, 0.001f, RM_STUDIO_WRITE_SAFE_ONLY));

    /* Yaw 速度环前馈（满杆附加输出，N*m），SAFE_ONLY。 */
    RM_STUDIO_REG(RM_StudioRegisterParamF32(
        "Gimbal", "RoughYawFeedForward", &state.rough_yaw_feedforward,
        0.0f, 5.0f, 0.1f, 0.5f, RM_STUDIO_WRITE_SAFE_ONLY));
    RM_STUDIO_REG(RM_StudioRegisterParamF32(
        "Gimbal", "FineYawFeedForward", &state.fine_yaw_feedforward,
        0.0f, 5.0f, 0.1f, 0.5f, RM_STUDIO_WRITE_SAFE_ONLY));
}

/* ====================== Pitch 对象（DM4310，CAN1） ====================== */
static void RM_StudioRegisterPitchBlock(void)
{
    if (DM4310_Pitch.positionPID != NULL)
    {
        /* 位置环对象：u=Pitch.PosOut(rad/s) -> y=Pitch.Angle(rad) */
        RM_STUDIO_REG(RM_StudioRegister_Pitch(&DM4310_Pitch.targetangle,
                                              &DM4310_Pitch.realangle,
                                              &DM4310_Pitch.positionPID->error));
        RM_STUDIO_REG(RM_StudioRegisterWatchF32(
            "Gimbal", "Pitch.PosOut", &DM4310_Pitch.positionPID->output,
            "rad/s", 100, 500));
        RM_STUDIO_REG(RM_StudioRegisterPitchParams_Position(
            &DM4310_Pitch.positionPID->kp, &DM4310_Pitch.positionPID->ki,
            &DM4310_Pitch.positionPID->kd, RM_STUDIO_WRITE_LIVE));

         /* Pitch 微分滤波器参数 */
        RM_STUDIO_REG(RM_StudioRegisterParamF32(
            "Gimbal", "Pitch_Pos.Filter_Param", &DM4310_Pitch.positionPID->filter_param,
            0.0f, 1.0f, 0.1f, 0.5f, RM_STUDIO_WRITE_LIVE));
    }
    else
    {
        ++g_rm_studio_register_failures;
    }

    if (DM4310_Pitch.speedPID != NULL)
    {
        /* 速度环对象：u=Pitch.SpeedOut(N*m) -> y=Pitch.Rate(rad/s) */
        RM_STUDIO_REG(RM_StudioRegisterWatchF32(
            "Gimbal", "Pitch.SpeedOut", &DM4310_Pitch.speedPID->output,
            "N*m", 100, 500));
        RM_STUDIO_REG(RM_StudioRegisterPitchParams_Speed(
            &DM4310_Pitch.speedPID->kp, &DM4310_Pitch.speedPID->ki,
            &DM4310_Pitch.speedPID->kd, RM_STUDIO_WRITE_LIVE));

        /* Pitch 微分滤波器参数 */
        RM_STUDIO_REG(RM_StudioRegisterParamF32(
            "Gimbal", "Pitch_Speed.Filter_Param", &DM4310_Pitch.speedPID->filter_param,
            0.0f, 1.0f, 0.1f, 0.5f, RM_STUDIO_WRITE_LIVE));

        /* 当前档位 Pitch 速度环前馈值（满杆附加输出，N*m）。 */
        RM_STUDIO_REG(RM_StudioRegisterWatchF32(
            "Gimbal", "PitchFeedForward", &DM4310_Pitch.speedPID->forfeed,
            "N*m", 100, 500));
        RM_STUDIO_REG(RM_StudioRegisterWatchF32(
            "Gimbal", "PitchFeedForwardInput", &DM4310_Pitch.speedPID->forfeed_param,
            "", 100, 500));
    }
    else
    {
        ++g_rm_studio_register_failures;
    }

    RM_STUDIO_REG(RM_StudioRegisterWatchF32(
        "Gimbal", "Pitch.Rate", &DM4310_Pitch.realrotationrate,
        "rad/s", 100, 500));
    /* 原速度映射 Watch（保留注释，已改用角度步长映射）：
    RM_STUDIO_REG(RM_StudioRegisterWatchF32(
        "State", "PitchSpeedSetpoint", &state.gymba_pitch_speed,
        "rad/s", 100, 500));
    */
    RM_STUDIO_REG(RM_StudioRegisterWatchF32(
        "State", "PitchAngleSetpoint", &state.gymba_pitch_angle_step,
        "rad/1ms", 100, 500));

    /* 原 Pitch 档位速度设置（保留注释，已改用角度步长映射）：
    RM_STUDIO_REG(RM_StudioRegisterParamF32(
        "Gimbal", "RoughPitchSpeed", &state.rough_pitch_speed,
        0.0f, 10.0f, 0.1f, 0.5f, RM_STUDIO_WRITE_SAFE_ONLY));
    RM_STUDIO_REG(RM_StudioRegisterParamF32(
        "Gimbal", "FinePitchSpeed", &state.fine_pitch_speed,
        0.0f, 10.0f, 0.1f, 0.5f, RM_STUDIO_WRITE_SAFE_ONLY));
    */

    /* Pitch 档位角度步长设置（SAFE_ONLY）；单位 rad/1ms。 */
    RM_STUDIO_REG(RM_StudioRegisterParamF32(
        "Gimbal", "RoughPitchAngle", &state.rough_pitch_angle_step,
        0.0f, 0.01f, 0.0001f, 0.001f, RM_STUDIO_WRITE_SAFE_ONLY));
    RM_STUDIO_REG(RM_StudioRegisterParamF32(
        "Gimbal", "FinePitchAngle", &state.fine_pitch_angle_step,
        0.0f, 0.01f, 0.0001f, 0.001f, RM_STUDIO_WRITE_SAFE_ONLY));

    /* Pitch 速度环前馈（满杆附加输出，N*m），SAFE_ONLY。 */
    RM_STUDIO_REG(RM_StudioRegisterParamF32(
        "Gimbal", "RoughPitchFeedForward", &state.rough_pitch_feedforward,
        0.0f, 5.0f, 0.1f, 0.5f, RM_STUDIO_WRITE_SAFE_ONLY));
    RM_STUDIO_REG(RM_StudioRegisterParamF32(
        "Gimbal", "FinePitchFeedForward", &state.fine_pitch_feedforward,
        0.0f, 5.0f, 0.1f, 0.5f, RM_STUDIO_WRITE_SAFE_ONLY));
}

/* ======================= Dial 对象（DM4310） ======================= */
static void RM_StudioRegisterDialBlock(void)
{
    if (DM4310.positionPID != NULL)
    {
        /* 位置环对象：u=Dial.PosOut(rad/s) -> y=Dial.Angle(rad) */
        RM_STUDIO_REG(RM_StudioRegister_Dial(&DM4310.targetangle,
                                             &DM4310.realangle,
                                             &DM4310.positionPID->error));
        RM_STUDIO_REG(RM_StudioRegisterWatchF32(
            "Dial", "PosOut", &DM4310.positionPID->output,
            "rad/s", 100, 500));
        RM_STUDIO_REG(RM_StudioRegisterDialParams_Position(
            &DM4310.positionPID->kp, &DM4310.positionPID->ki,
            &DM4310.positionPID->kd, RM_STUDIO_WRITE_LIVE));

        /* Dial 微分滤波器参数 */
        RM_STUDIO_REG(RM_StudioRegisterParamF32(
            "Dial", "Pos.Filter_Param", &DM4310.positionPID->filter_param,
            0.0f, 1.0f, 0.1f, 0.5f, RM_STUDIO_WRITE_LIVE));
    }
    else
    {
        ++g_rm_studio_register_failures;
    }

    if (DM4310.speedPID != NULL)
    {
        /* 速度环对象：u=Dial.SpeedOut(N*m) -> y=Dial.Rate(rad/s) */
        RM_STUDIO_REG(RM_StudioRegisterWatchF32(
            "Dial", "SpeedOut", &DM4310.speedPID->output,
            "N*m", 100, 500));
        RM_STUDIO_REG(RM_StudioRegisterDialParams_Speed(
            &DM4310.speedPID->kp, &DM4310.speedPID->ki,
            &DM4310.speedPID->kd, RM_STUDIO_WRITE_LIVE));

        /* Dial 微分滤波器参数 */
        RM_STUDIO_REG(RM_StudioRegisterParamF32(
            "Dial", "Speed.Filter_Param", &DM4310.speedPID->filter_param,
            0.0f, 1.0f, 0.1f, 0.5f, RM_STUDIO_WRITE_LIVE));
    }
    else
    {
        ++g_rm_studio_register_failures;
    }

    RM_STUDIO_REG(RM_StudioRegisterWatchF32(
        "Dial", "Rate", &DM4310.realrotationrate,
        "rad/s", 100, 500));
}

/* ================= Shooter 对象（DJI3508 x3） ================= */
static void RM_StudioRegisterShooterBlock(void)
{
    for (int i = 0; i < 3; ++i)
    {
        if (DJI3508[i].speedPID == NULL)
        {
            ++g_rm_studio_register_failures;
            continue;
        }

        /* 速度环对象：u=FricN.SpeedOut(电流指令) -> y=FricN.Speed(rad/s)。
         * 摩擦轮没有位置环，positionPID 固定为 NULL，不要访问它。 */
        RM_STUDIO_REG(RM_StudioRegisterWatchF32(
            "Shooter", kShooterWatchNames[i][0],
            &DJI3508[i].targetrotationrate, "rad/s", 100, 500));
        RM_STUDIO_REG(RM_StudioRegisterWatchF32(
            "Shooter", kShooterWatchNames[i][1],
            &DJI3508[i].realrotationrate, "rad/s", 100, 500));
        RM_STUDIO_REG(RM_StudioRegisterWatchF32(
            "Shooter", kShooterWatchNames[i][2],
            &DJI3508[i].speedPID->error, "rad/s", 100, 500));
        RM_STUDIO_REG(RM_StudioRegisterWatchF32(
            "Shooter", kShooterWatchNames[i][3],
            &DJI3508[i].speedPID->output, "cmd", 100, 500));

        RM_STUDIO_REG(RM_StudioRegisterShooterParamsAt(
            (uint8_t)(i + 1),
            &DJI3508[i].speedPID->kp,
            &DJI3508[i].speedPID->ki,
            &DJI3508[i].speedPID->kd,
            RM_STUDIO_WRITE_LIVE));

        /* Shooter 微分滤波器参数 */
        RM_STUDIO_REG(RM_StudioRegisterParamF32(
            "Shooter", kShooterFilterNames[i], &DJI3508[i].speedPID->filter_param,
            0.0f, 1.0f, 0.1f, 0.5f, RM_STUDIO_WRITE_LIVE));
    }

    RM_STUDIO_REG(RM_StudioRegisterWatchF32(
        "State", "ShootSpeedSetpoint", &state.shoot_speed,
        "rpm", 100, 500));

    /* Shooter 档位速度（电机转子 rpm），SAFE_ONLY。 */
    RM_STUDIO_REG(RM_StudioRegisterParamF32(
        "Shooter", "ReadySpeed", &state.ready_shoot_speed,
        0.0f, 10000.0f, 100.0f, 500.0f, RM_STUDIO_WRITE_SAFE_ONLY));
    RM_STUDIO_REG(RM_StudioRegisterParamF32(
        "Shooter", "PushSpeed", &state.push_shoot_speed,
        0.0f, 10000.0f, 100.0f, 500.0f, RM_STUDIO_WRITE_SAFE_ONLY));
}

/* ===================== 遥控器状态/控制量 ===================== */
static void RM_StudioRegisterRemoteBlock(void)
{
    /* rc_ctrl 的标志/拨杆都是 1 字节，不能用 float Watch 读取。 */
    RM_STUDIO_REG(RM_StudioRegisterWatch(
        "State", "Online", &rc_ctrl.online, RM_STUDIO_WATCH_BOOL, "",
        100, 500));
    RM_STUDIO_REG(RM_StudioRegisterWatch(
        "State", "Protect", &rc_ctrl.protect, RM_STUDIO_WATCH_BOOL, "",
        100, 500));
    RM_STUDIO_REG(RM_StudioRegisterWatch(
        "State", "Armed", &rc_ctrl.armed, RM_STUDIO_WATCH_BOOL, "",
        100, 500));
    RM_STUDIO_REG(RM_StudioRegisterWatch(
        "Control", "Right", &rc_ctrl.rc.s2, RM_STUDIO_WATCH_U8, "",
        100, 500));
    RM_STUDIO_REG(RM_StudioRegisterWatch(
        "Control", "Left", &rc_ctrl.rc.s1, RM_STUDIO_WATCH_U8, "",
        100, 500));
}

#endif

void RM_StudioTask(void *argument)
{
    (void)argument;

    for (;;)
    {
        /* 周期调用以累加 DWT 周期，防止 CYCCNT 回绕丢失时间。 */
        (void)RM_StudioNowUs();
        /* 兼容 UART 错误后 HAL 把 RxState 复位的情况。 */
        RM_StudioStartUartRx();
        RM_Process();
        osDelay(1);
    }
}

void RM_StudioBoardInit(void)
{
    /* ---------------- 按对象分块注册 ---------------- */
    #if COLLECET_FLAG == 0
    RM_StudioRegisterYawBlock();
    RM_StudioRegisterPitchBlock();
    RM_StudioRegisterDialBlock();
    RM_StudioRegisterShooterBlock();
    RM_StudioRegisterRemoteBlock();

    #elif COLLECET_FLAG == 1
    RM_StudioRegisterWatchF32("DataCollect", "Input",
                              &g_data_collect_input, "", 100, 500);
    RM_StudioRegisterWatchU32("DataCollect", "ElapsedMs",
                              &g_data_collect_elapsed_ms, "ms", 100, 500);
    RM_StudioRegisterWatchU32("DataCollect", "TxErrors",
                              &g_data_collect_tx_errors, "", 10, 50);
    #endif

    /* ---------------- 时基 / 安全状态 ---------------- */

    RM_StudioInitTimebase();
    RM_STUDIO_REG(RM_StudioRegisterClock(
        &RM_StudioNowMs,
        (s_timebase_ready != 0U) ? &RM_StudioNowUs : NULL));

    RM_STUDIO_REG(RM_StudioRegisterVehicleState(&RM_StudioVehicleStateHook));

    /* 发送走双口适配（UART10/UART7 中当前活动的那个）。 */
    RM_STUDIO_REG(RM_StudioRegisterUartWrite(&RM_StudioUartWrite));

    /* 默认：HAL_GetTick + RAM Flash 回退。
     * 接入真实 Flash 后可在 RM_StudioInit() 前注册：
     *   RM_STUDIO_REG(RM_StudioRegisterStorage(FlashRead, FlashErase,
     *                                          FlashWrite, 4096));
     * 若使用其他时钟，可注册：
     *   RM_STUDIO_REG(RM_StudioRegisterClock(GetMs, GetUs));
     */

    RM_StudioInit();

    /* 启动 UART10 和 UART7 接收中断。 */
    RM_StudioStartUartRx();
}
