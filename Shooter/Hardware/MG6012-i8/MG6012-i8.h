#ifndef _MG6012_I8_H_
#define _MG6012_I8_H_

/* 本头文件用到 motor_t / motor_control_mode / QueueHandle_t，必须自包含 */
#include "motor_init.h"

//gimbal pitch
#define GIMBAL_PITCH_CAN_INDEX          SYSTEM_CAN1_INDEX
#define GIMBAL_PITCH_MOTOR_MODEL        MOTOR_MG6012
#define GIMBAL_PITCH_MOTOR_ID           0x01U
#define GIMBAL_PITCH_TX_ID              (0x140U + GIMBAL_PITCH_MOTOR_ID) 

#define GIMBAL_PITCH_FEEDBACK_ID        0x141U
#define GIMBAL_PITCH_MOTOR_MASK         0x1FFFFFF0U
#define GIMBAL_PITCH_ZERO_POINT         56183U
#define GIMBAL_PITCH_DIRECTION          1
#define GIMBAL_PITCH_CONTROL_MODE       MODE_TORQUE

//位置环输出的是目标转速(rad/s)（纯 P，速度环负责阻尼）
#define GIMBAL_PITCH_POS_KP             6.0f
#define GIMBAL_PITCH_POS_KI             0.0f
#define GIMBAL_PITCH_POS_KD             0.0f
#define GIMBAL_PITCH_POS_OUT_MAX        4.0f
#define GIMBAL_PITCH_POS_INT_MAX        5.0f
#define GIMBAL_PITCH_POS_FILTER_PARAM   0.3f

//速度环输出的是力矩电流 iq(-2048~2048)（基于真实输出轴角速度，带抗饱和 KI，最大 I 输出限在 300 iq）
#define GIMBAL_PITCH_SPEED_KP           120.0f
#define GIMBAL_PITCH_SPEED_KI           0.12f
#define GIMBAL_PITCH_SPEED_KD           0.0f
#define GIMBAL_PITCH_SPEED_OUT_MAX      900.0f
#define GIMBAL_PITCH_SPEED_INT_MAX      2500.0f
#define GIMBAL_PITCH_SPEED_FILTER_PARAM 0.3f

//PID参数
#define MG6012_PI               3.1415926535f
#define MG6012_GEAR_RATIO       8.0f                            //MG6012-i8 8:1 行星减速比（0xA1 反馈 speed 为转子 dps）
#define MG6012_DEG2RAD          (MG6012_PI / 180.0f)
#define MG6012_RAD2DEG          (180.0f / MG6012_PI)
#define MG6012_ENC2RAD          (2.0f * MG6012_PI / 65536.0f)   //16位编码器 -> rad

//瓴控指令字
#define LK_CMD_RUN              0x88U   //电机运行/使能（V2.35）
#define LK_CMD_CLEAR_ERROR      0x9BU   //清除电机错误标志
#define LK_CMD_TORQUE           0xA1U   //转矩闭环
#define LK_CMD_MULTI_TURN       0xA4U   //多圈位置闭环（内部位置环）
#define LK_CMD_READ_STATE       0x9CU   //读状态2

#define MG6012_MAX_SPEED_DPS    200U

/* 疯转阈值(rad/s)：正常控制最多只能指令到 POS_OUT_MAX 的 1.5 倍 *
 * 若实测物理最高转速低于 18 rad/s，请把 MG6012_OVER_SPEED_RAD 改小（例如 10.0f）*/
#define MG6012_OVER_SPEED_RAD   (GIMBAL_PITCH_POS_OUT_MAX * MG6012_OVER_RATIO)                 /* 18 rad/s */
#define MG6012_OVER_SPEED_A4    (MG6012_MAX_SPEED_DPS * MG6012_DEG2RAD * MG6012_OVER_RATIO)   /* 5.24 rad/s */

//安全参数——>防堵转和疯转
#define MG6012_OVER_RATIO       1.5f                            //正常指令上限的倍数
#define MG6012_OVER_CNT         50U                             //持续 50ms 判定疯转
#define MG6012_STALL_SPEED      0.30f                           //输出轴 rad/s，低于此值视为不转
#define MG6012_STALL_CURRENT    (GIMBAL_PITCH_SPEED_OUT_MAX * 0.85f) //iq 指令饱和阈值
#define MG6012_STALL_ANGLE      0.30f                           //rad，位置误差阈值(约17°)
#define MG6012_STALL_CNT        600U                            //持续 600ms 判定堵转
#define MG6012_RECOVER_CNT      300U                            //故障消失 300ms 后解除

extern motor_t MG6012_i8;

void MGMotorInit(motor_t *motor);
void MG6012_i8Motor_ParaHandle(motor_t *mot, uint8_t adata[]);
void MG6012_i8Enable(QueueHandle_t can_tx_queue);
void MG6012_i8ClearError(QueueHandle_t can_tx_queue);
static float MG6012_WrapPi(float angle);
void MG6012_i8Control(void);
void MG6012_i8Send(QueueHandle_t can_tx_queue);
void MG6012_i8Release(void);
void MG6012_i8SetZero(void);
void MG6012_Judge(void);

#endif