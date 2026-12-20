#ifndef _DM6006_H_
#define _DM6006_H_

/* 本头文件用到 motor_t / motor_control_mode / QueueHandle_t，必须自包含 */
#include "motor_init.h"

//gimbal yaw（新接线在 CAN1，与 3 个摩擦轮 DJI3508 共总线）
#define GIMBAL_YAW_CAN_INDEX          SYSTEM_CAN1_INDEX
#define GIMBAL_YAW_MOTOR_TYPE         MOTOR_DM6006
#define GIMBAL_YAW_MOTOR_ID           0x07U
#define GIMBAL_YAW_FEEDBACK_ID        0x017U
#define GIMBAL_YAW_MOTOR_MASK         0x1FFFFFFFU
#define GIMBAL_YAW_ZERO_POINT         59274U
#define GIMBAL_YAW_DIRECTION           1
#define GIMBAL_YAW_CONTROL_MODE       MODE_MIT

//PI参数
#define DM6006_PI               3.1415926535f
#define DM6006_TWO_PI           (2.0f * DM6006_PI)

//DM6006 MIT 协议量程: ±12.5rad / ±45rad/s / ±20N·m
#define DM6006_P_MIN                  (-12.5f)
#define DM6006_P_MAX                  (12.5f)
#define DM6006_V_MIN                  (-45.0f)
#define DM6006_V_MAX                  (45.0f)
#define DM6006_T_MIN                  (-20.0f)
#define DM6006_T_MAX                  (20.0f)
#define DM6006_KP_MIN                 (0.0f)
#define DM6006_KP_MAX                 (500.0f)
#define DM6006_KD_MIN                 (0.0f)
#define DM6006_KD_MAX                 (5.0f)

//位置环输出的是目标转速(rad/s)
#define GIMBAL_YAW_POS_KP             1.5f
#define GIMBAL_YAW_POS_KI             0.0f
#define GIMBAL_YAW_POS_KD             5.0f
#define GIMBAL_YAW_POS_OUT_MAX        10.0f
#define GIMBAL_YAW_POS_INT_MAX        5.0f
#define GIMBAL_YAW_POS_FILTER_PARAM   0.3f

//速度环输出的是力矩(N·m)
#define GIMBAL_YAW_SPEED_KP           1.0f
#define GIMBAL_YAW_SPEED_KI           0.0f
#define GIMBAL_YAW_SPEED_KD           0.0f
#define GIMBAL_YAW_SPEED_OUT_MAX      20.0f
#define GIMBAL_YAW_SPEED_INT_MAX      200.0f
#define GIMBAL_YAW_SPEED_FILTER_PARAM 0.3f

//安全参数——>防堵转和疯转
#define DM6006_OVER_RATIO       1.5f                            //正常指令上限的倍数
#define DM6006_OVER_CNT         50U                             //持续 50ms 判定疯转
#define DM6006_STALL_SPEED      2.0f                            //rad/s，低于此值视为不转
#define DM6006_STALL_TORQUE     (DM6006_T_MAX * 100.0f * 0.8f)  //力矩指令饱和阈值
#define DM6006_STALL_ANGLE      0.20f                           //rad，位置误差阈值(约11.5°)
#define DM6006_STALL_CNT        250U                            //持续 250ms 判定堵转
#define DM6006_RECOVER_CNT      300U                            //故障消失 300ms 后解除

extern motor_t DM6006;

void DM6006_MotorInit(motor_t *mot);
void DM6006Motor_ParaHandle(motor_t *mot, uint8_t adata[]);
void DM6006Control(void);
void DM6006Enable(QueueHandle_t can_tx_queue);
void DM6006Send(QueueHandle_t can_tx_queue);
void DM6006Release(void);
void DM6006_Judge(void);

#endif
