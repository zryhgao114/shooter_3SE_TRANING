#ifndef _SYSTEM_H_
#define _SYSTEM_H_

/* FreeRTOS 必须先于 queue/task 包含 */
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

/* 各子模块自己的头文件（类型、extern、接口都在各自头里） */
#include "Remote_Control.h"
#include "can.h"
#include "motor_init.h"
#include "Gymba_state.h"
#include "Shooter_state.h"

/* ============================================================
 * 一、应用主状态（枚举 + 结构体）
 * ============================================================ */

typedef enum
{
    LOCKED = 0U,
    PROTECT,
    ROUGH,
    FINE
} rc_state_t;

typedef enum
{
    STOP = 0U,
    READY,
    PUSH,
    BLOCK,
    LOAD
} shoot_state_t;

typedef struct
{
    rc_state_t     rc_state;
    shoot_state_t  shoot_state;

    float shoot_speed;          /* 摩擦轮目标，电机转子 rpm */

    /* 云台角度映射：摇杆满量程时，每个 1ms 控制周期累加的角度步长（rad）。 */
    float gymba_yaw_angle_step;
    float gymba_pitch_angle_step;

    // 原速度映射参数（保留注释，已改用角度步长映射）：
    // float gymba_yaw_speed;      /* 云台 yaw 目标角速度，rad/s */
    // float gymba_pitch_speed;    /* 云台 pitch 目标角速度，rad/s */

    /* 可通过 RM Studio 在线调节的档位设置（StateUpdate 使用这些变量）。 */
    // 原速度档位参数（保留注释，已改用角度步长映射）：
    // float rough_yaw_speed;      /* ROUGH 档 yaw 角速度，rad/s */
    // float fine_yaw_speed;       /* FINE 档 yaw 角速度，rad/s */
    // float rough_pitch_speed;    /* ROUGH 档 pitch 角速度，rad/s */
    // float fine_pitch_speed;     /* FINE 档 pitch 角速度，rad/s */
    float rough_yaw_angle_step;      /* ROUGH 档 yaw 每 1ms 角度步长，rad */
    float fine_yaw_angle_step;       /* FINE 档 yaw 每 1ms 角度步长，rad */
    float rough_pitch_angle_step;    /* ROUGH 档 pitch 每 1ms 角度步长，rad */
    float fine_pitch_angle_step;     /* FINE 档 pitch 每 1ms 角度步长，rad */

    /* 云台速度环前馈系数：对应档位摇杆满量程时附加到速度环输出的值。
     * Yaw 与 Pitch 单位均为 N*m。 */
    float rough_yaw_feedforward;
    float fine_yaw_feedforward;
    float rough_pitch_feedforward;
    float fine_pitch_feedforward;

    float ready_shoot_speed;    /* READY 档摩擦轮目标，电机转子 rpm */
    float push_shoot_speed;     /* PUSH 档摩擦轮目标，电机转子 rpm */
} system_state_t;

extern system_state_t state;
extern RC_Ctrl_t      now;      /* 遥控快照，StateUpdate 里更新 */

/* ============================================================
 * 二、CAN 索引 / 任务周期 / 任务句柄 / 栈和优先级
 * ============================================================ */

/* CAN1：yaw DM6006 + 3 个摩擦轮 DJI3508；CAN2：pitch DM4310 + 拨盘 DM4310 */
#define SYSTEM_CAN1_INDEX       0U
#define SYSTEM_CAN2_INDEX       1U

#define TASK_TRANSMIT_PERIOD_MS 10U

extern TaskHandle_t    GymbaTaskHandle;
extern TaskHandle_t    ShootTaskHandle;
extern TaskHandle_t  CANTransmitHandle;
extern TaskHandle_t UARTTransmitHandle;
extern TaskHandle_t DecisionTaskHandle;
extern TaskHandle_t   RemoteTaskHandle;

#define SHOOT_TASK_SIZE            512U
#define GYMBA_YASK_SIZE            512U
#define UART_TRANSMIT_SIZE         256U
#define CAN_TRANSMIT_SIZE          256U
#define TASK_DECISION_SIZE         256U
#define REMOTE_TASK_SIZE           256U
#define RM_STUDIOTASK_SIZE         512U

#define SHOOT_TASK_PRIORITY          4U
#define GYMBA_YASK_PRIORITY          4U
#define UART_TRANSMIT_PRIORITY       2U
#define CAN_TRANSMIT_PRIORITY        5U
#define TASK_DECISION_PRIORITY       4U
#define REMOTE_TASK_PRIORITY         4U
#define RM_STUDIOTASK_PRIORITY       3U

/* ============================================================
 * 三、调试要改的参数
 *    调车时基本只动这一段；模块内部不再各自写一份默认值。
 * ============================================================ */

/* ---- 原云台速度映射参数（保留注释，已改用角度步长映射）： */
// #define ROUGH_GYMBA_YAW_SPEED       4.0f
// #define FINE_GYMBA_YAW_SPEED        2.0f
// #define ROUGH_GYMBA_PITCH_SPEED     2.0f
// #define FINE_GYMBA_PITCH_SPEED      1.0f

/* 云台速度环前馈缺省值（运行期可在 RM Studio 的 Gimbal 组调整）。 */
#define ROUGH_GYMBA_YAW_FOR_SPEED      1.0f
#define FINE_GYMBA_YAW_FOR_SPEED       0.5f
#define ROUGH_GYMBA_PITCH_FOR_SPEED    0.5f
#define FINE_GYMBA_PITCH_FOR_SPEED     0.2f

/* ---- 云台：角度映射；摇杆满量程时每个 1ms 控制周期累加的角度步长，单位 rad ----
 * ROUGH 档步长大于 FINE 档；默认值相当于原速度默认值 × 0.001s。
 * yaw 不设绝对角度上限；pitch 到 GYMBA_PITCH_MIN_DEG/MAX_DEG 后停止。 */
#define ROUGH_GYMBA_YAW_ANGLE_STEP      0.004f
#define FINE_GYMBA_YAW_ANGLE_STEP       0.002f
#define ROUGH_GYMBA_PITCH_ANGLE_STEP    0.002f
#define FINE_GYMBA_PITCH_ANGLE_STEP     0.001f

#define GYMBA_PERIOD_S              0.001f
#define GYMBA_RC_STICK_MAX          660.0f
#define GYMBA_RC_STICK_DEADZONE     10

/* yaw 不做绝对角度限制：目标角可连续累加，实现 360° 及以上旋转。
 * 注意 DM6006 的 MIT 位置字段量程是 ±12.5rad，控制层会自动取最近的一圈。 */

/* pitch 机械限位（度，电机协议位置乘方向后的坐标） */
#define GYMBA_PITCH_MIN_DEG         (0.0f)
#define GYMBA_PITCH_MAX_DEG         (20.0f)
#define GYMBA_PITCH_TRIP_MARGIN_DEG 2.0f

/* yaw 堵转 */
#define GYMBA_YAW_STALL_ERR_RAD     0.50f
#define GYMBA_YAW_STALL_SPEED_RAD   0.25f
#define GYMBA_YAW_STALL_MS          500U

/* 退出堵转锁存 */
#define GYMBA_YAW_CENTER_STICK      0.15f
#define GYMBA_YAW_CENTER_MS         150U
#define GYMBA_YAW_STALL_REVERSE     0.30f

/* 反馈超时 / DM 补使能周期（yaw 与 pitch 共用） */
#define GYMBA_FB_TIMEOUT_MS         20U
#define GYMBA_DM_ENABLE_PERIOD_MS   500U

/* ---- 发射：READY=慢速待机，PUSH=加速到稳定；单位：电机转子 rpm ---- */
#define READY_SHOOT_SPEED           2000.0f
#define PUSH_SHOOT_SPEED            5000.0f

#define SHOOT_PERIOD_S              0.001f
#define SHOOT_FRIC_RAMP_RAD_S2      20.0f       /* 摩擦轮升降速斜坡，rad/s² */
#define SHOOT_FRIC_READY_RATIO      0.95f       /* 实际转速达到目标的这个比例才允许拨弹 */

/*
 * 拨盘一格一格推：大角度/小角度交替连续拨动，第一格从大角度开始。
 * 要改步距只改下面两个角度宏；RAD 宏自动换算。
 */
#define SHOOT_STIR_STEP_LARGE_DEG   60.0f
#define SHOOT_STIR_STEP_SMALL_DEG   30.0f
#define SHOOT_STIR_STEP_LARGE_RAD   (SHOOT_STIR_STEP_LARGE_DEG * 0.017453292519943295f)
#define SHOOT_STIR_STEP_SMALL_RAD   (SHOOT_STIR_STEP_SMALL_DEG * 0.017453292519943295f)
/* 单次 P_des 增量不能超过 π（位置速度模式最短路径），大步距拆成 ≤120° 的子步连续走完 */
#define SHOOT_STIR_SUBSTEP_MAX_DEG  120.0f
#define SHOOT_STIR_SUBSTEP_MAX_RAD  (SHOOT_STIR_SUBSTEP_MAX_DEG * 0.017453292519943295f)
#define SHOOT_STIR_MAX_PENDING_RAD  0.25f       /* 上一格误差小于此值才接受下一发 */
#define SHOOT_STIR_STEP_SIGN        (+1)
/* 大角度 -> 小角度 为一个周期；大小之间停 1s，周期之间停 3s */
#define SHOOT_STIR_GAP_MS           1000U
#define SHOOT_STIR_CYCLE_GAP_MS     3000U

/* ---- LOAD（S1 上=1，S2 下=3，此时云台为 FINE）：拨盘缓慢匀速向上推弹 ---- */
#define SHOOT_LOAD_PUSH_TIME_MS     2000U       /* 推动持续时间，可调 */
#define SHOOT_LOAD_SPEED_RAD_S      0.5f        /* 拨盘匀速速度（约 28.6°/s） */
#define SHOOT_LOAD_DIRECTION_SIGN   (+1)        /* +1 在拨盘坐标里为向上推 */

/* PROTECT 状态下的摩擦轮紧急制动：高速限幅满幅，低速按速度比例收回，避免低速满幅反接抖动 */
#define SHOOT_FRIC_PROTECT_BRAKE_CURRENT_MAX 16000.0f /* 制动电流硬限幅 */
#define SHOOT_FRIC_PROTECT_BRAKE_KP          2000.0f  /* 制动电流 = |轮速| × KP，8rad/s 以上饱和 */
#define SHOOT_FRIC_PROTECT_START_RAD_S       0.50f    /* 进入制动，带回差避免零速附近来回触发 */
#define SHOOT_FRIC_PROTECT_STOP_RAD_S        0.20f    /* 低于此速度退出本段制动 */

#define SHOOT_FB_TIMEOUT_MS         20U
#define SHOOT_DM_ENABLE_PERIOD_MS   500U

#ifndef COLLECET_FLAG
#define COLLECET_FLAG               0           //用于启动数据收集
#endif

#endif
