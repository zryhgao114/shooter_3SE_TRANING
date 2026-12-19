#ifndef _DM4310_H_
#define _DM4310_H_

/* 本头文件用到 motor_t / motor_control_mode / QueueHandle_t，必须自包含 */
#include "motor_init.h"

//dial（与云台 yaw DM6006 共 CAN2）
#define DIAL_CAN_INDEX          SYSTEM_CAN2_INDEX
#define DIAL_MOTOR_TYPE         MOTOR_DM4310
#define DIAL_MOTOR_ID           (0x08U + 0x100U)
#define DIAL_FEEDBACK_ID        0x018U
#define DIAL_MASK               0x1FFFFFFFU
#define DIAL_ZERO_POINT         59274U
#define DIAL_DIRECTION           1
#define DIAL_CONTROL_MODE       MODE_MIT

//PI参数
#define DIAL_PI                 3.1415926535f
#define DIAL_TWO_PI             (2.0f * DIAL_PI)

//DM4310 MIT 协议量程: ±12.5rad / ±30rad/s / ±10N·m
#define DIAL_P_MIN                  (-12.5f)
#define DIAL_P_MAX                  (12.5f)
#define DIAL_V_MIN                  (-30.0f)
#define DIAL_V_MAX                  (30.0f)
#define DIAL_T_MIN                  (-10.0f)
#define DIAL_T_MAX                  (10.0f)
#define DIAL_KP_MIN                 (0.0f)
#define DIAL_KP_MAX                 (500.0f)
#define DIAL_KD_MIN                 (0.0f)
#define DIAL_KD_MAX                 (5.0f)

//位置环输出的是目标转速(rad/s)
#define DIAL_POS_KP                 10.0f
#define DIAL_POS_KI                 0.0f
#define DIAL_POS_KD                 0.0f
#define DIAL_POS_OUT_MAX            20.0f
#define DIAL_POS_INT_MAX            5.0f
#define DIAL_POS_FILTER_PARAM       0.3f

//速度环输出的是力矩(N·m)
#define DIAL_SPEED_KP               2.0f
#define DIAL_SPEED_KI               0.2f
#define DIAL_SPEED_KD               0.0f
#define DIAL_SPEED_OUT_MAX          10.0f
#define DIAL_SPEED_INT_MAX          50.0f
#define DIAL_SPEED_FILTER_PARAM     0.3f
#

//安全参数——>防堵转和疯转
#define DM4310_OVER_RATIO       1.5f                            //正常指令上限的倍数
#define DM4310_OVER_CNT         50U                             //持续 50ms 判定疯转
#define DM4310_STALL_SPEED      2.0f                            //rad/s，低于此值视为不转
#define DM4310_STALL_TORQUE     (DIAL_T_MAX * 100.0f * 0.8f)    //力矩指令饱和阈值
#define DM4310_STALL_ANGLE      0.30f                           //rad，位置误差阈值(约17°)
#define DM4310_STALL_CNT        200U                            //持续 200ms 判定堵转
#define DM4310_RECOVER_CNT      300U                            //故障消失 300ms 后解除

extern motor_t DM4310;

void DM4310_MotorInit(motor_t *mot);
void DM4310Motor_ParaHandle(motor_t *mot, uint8_t adata[]);
void DM4310Control(void);
void DM4310Enable(QueueHandle_t can_tx_queue);
void DM4310Send(QueueHandle_t can_tx_queue);
void DM4310Release(void);
void DM4310_Judge(void);

#endif