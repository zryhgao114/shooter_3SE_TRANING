#ifndef _DM4310_PITCH_H_
#define _DM4310_PITCH_H_

/* 本头文件用到 motor_t / motor_control_mode / QueueHandle_t，必须自包含 */
#include "motor_init.h"

/*
 * 云台 pitch：DM4310（MIT 模式），新接线挂在 FDCAN2，与拨盘 DM4310 共总线。
 * 控制结构沿用 main 12.16 的云台 pitch：位置环 PID -> 速度环 PID -> 力矩，
 * 不再使用 LADRC；两环 PID 参数全部在本头文件配置。
 *
 * 电机调试助手里是“MIT 模式”：CAN ID = 0x06（按电机里实际配置的 CAN ID 字面值填），
 * Master ID = 0x16。MIT 控制帧/使能帧 ID 就等于配置的 CAN ID（0x06），
 * 不能再用位置速度模式的 float 帧；本驱动与拨盘的位置速度模式不同。
 * 反馈帧是统一的 MIT 位域格式。
 */
#define GIMBAL_PITCH_CAN_INDEX        SYSTEM_CAN2_INDEX
#define GIMBAL_PITCH_MOTOR_TYPE       MOTOR_DM4310
#define GIMBAL_PITCH_CAN_ID           0x06U
#define GIMBAL_PITCH_MOTOR_ID         GIMBAL_PITCH_CAN_ID
#define GIMBAL_PITCH_FEEDBACK_ID      0x16U
#define GIMBAL_PITCH_MOTOR_MASK       0x7FFU
#ifndef GIMBAL_PITCH_DIRECTION
#define GIMBAL_PITCH_DIRECTION        (-1)   /* 实测 +1 时推杆向上为低头 */
#endif
#define GIMBAL_PITCH_CONTROL_MODE     MODE_MIT

/* 固定标定值是电机协议坐标；不得在启动或反馈重连时自动重采样零位。 */
#ifndef GIMBAL_PITCH_ZERO_RAD
#define GIMBAL_PITCH_ZERO_RAD         (2.235396624f)
#endif

//PI参数
#define PITCH_DM_PI                   3.1415926535f
#define PITCH_DM_TWO_PI               (2.0f * PITCH_DM_PI)

/*
 * DM4310 反馈位域量程（MIT 格式，必须与电机上位机 PMAX/VMAX/TMAX 一致）。
 * 位置映射是对称的 ±PMAX：PMAX=3.14 时 P_MIN 必须也是 -3.14，
 * 只改 P_MAX 会让反馈位置整体偏移并缩小到约 1/4。
 */
#define PITCH_DM_P_MAX                (3.14f)
#define PITCH_DM_P_MIN                (-PITCH_DM_P_MAX)
#define PITCH_DM_V_MIN                (-30.0f)
#define PITCH_DM_V_MAX                (30.0f)
#define PITCH_DM_T_MIN                (-10.0f)
#define PITCH_DM_T_MAX                (10.0f)
#define PITCH_DM_KP_MIN               (0.0f)
#define PITCH_DM_KP_MAX               (500.0f)
#define PITCH_DM_KD_MIN               (0.0f)
#define PITCH_DM_KD_MAX               (5.0f)

/*
 * 位置环输出的是目标转速(rad/s)；速度环输出的是力矩(N*m)。
 * 首次上台架的保守初值，实机整定后按实测修改。
 * 力矩限幅 GIMBAL_PITCH_SPEED_OUT_MAX 同时是本路输出硬限幅。
 */
#define GIMBAL_PITCH_POS_KP           6.0f
#define GIMBAL_PITCH_POS_KI           0.0f
#define GIMBAL_PITCH_POS_KD           0.0f
#define GIMBAL_PITCH_POS_OUT_MAX      3.0f
#define GIMBAL_PITCH_POS_INT_MAX      5.0f
#define GIMBAL_PITCH_POS_FILTER_PARAM 0.3f

#define GIMBAL_PITCH_SPEED_KP         0.4f      /* 1.0 时实测 ±5N*m 来回打满自激震荡（减速箱齿隙） */
#define GIMBAL_PITCH_SPEED_KI         0.1f
#define GIMBAL_PITCH_SPEED_KD         0.0f
#define GIMBAL_PITCH_SPEED_OUT_MAX    5.0f      /* N*m，速度环输出/力矩硬限幅；DM4310 额定 3、峰值约 7，3.0 实测推不动 */
#define GIMBAL_PITCH_SPEED_INT_MAX    40.0f     /* 积分项最多 KI*40 = 4 N*m：KP 降低后卡住时仍能推到输出上限，堵转判据才可触发 */
/* 速度误差超过此值且与积分反号时清零积分，避免过冲后积分慢慢退造成来回震荡 */
#define GIMBAL_PITCH_SPEED_I_SEP      1.0f
#define GIMBAL_PITCH_SPEED_FILTER_PARAM 0.3f

//安全参数——>防堵转和疯转
#define PITCH_DM_OVER_RATIO       1.5f           /* 正常位置环最大指令转速的倍数 */
#define PITCH_DM_OVER_CNT         50U            /* 持续 50ms 判定疯转 */
#define PITCH_DM_STALL_SPEED      0.30f          /* rad/s，低于此值视为不转 */
#define PITCH_DM_STALL_TORQUE     (GIMBAL_PITCH_SPEED_OUT_MAX * 100.0f * 0.85f) /* 力矩指令饱和阈值 */
#define PITCH_DM_STALL_ANGLE      0.30f          /* rad，位置误差阈值(约17°) */
#define PITCH_DM_STALL_CNT        600U           /* 持续 600ms 判定堵转（锁存） */
#define PITCH_DM_STALL_PROGRESS_RAD 0.02f        /* 计时期间角度变化超过此值(约1.1°)视为仍在前进，重新计时 */

extern motor_t DM4310_Pitch;

void DM4310_PitchInit(void);
void DM4310_PitchParaHandle(motor_t *mot, uint8_t adata[]);
void DM4310_PitchControl(void);
void DM4310_PitchEnable(QueueHandle_t can_tx_queue);
void DM4310_PitchSend(QueueHandle_t can_tx_queue);
void DM4310_PitchRelease(void);
void DM4310_PitchJudge(void);
/* 疯转/堵转判据当前是否仍在累计（复位复核用） */
bool DM4310_PitchOverspeedPending(void);
bool DM4310_PitchStallPending(void);

#endif
