#ifndef _DJI3508_H_
#define _DJI3508_H_

/* 本头文件用到 motor_t / motor_control_mode / QueueHandle_t，必须自包含 */
#include "motor_init.h"

//shooter 摩擦轮，3个C620共用0x200一帧；与 pitch DM4310 共 CAN1
#define SHOOTER_FRIC_CAN_INDEX        SYSTEM_CAN1_INDEX
#define SHOOTER_FRIC_TX_ID            0x200U
#define SHOOTER_FRIC_MASK             0x700U
#define SHOOTER_FRIC_MOTOR_TYPE       MOTOR_3508
#define SHOOTER_FRIC_CONTROL_MODE     MODE_CURRENT
#define DJI3508_REDUCTIONRATIO        19
/*
 * 去掉反馈侧的 dir 后，实机三轮的 C620 原始转速符号与输出电流符号关系一致：
 * 正电流 -> 正反馈转速。因此三轮都用 FORWARD；反馈保持 C620 原始符号。
 */
#define SHOOTER_FRIC_DIR_1            FORWARD
#define SHOOTER_FRIC_DIR_2            FORWARD
#define SHOOTER_FRIC_DIR_3            FORWARD

#define SHOOTER_FRIC_LEFT_MOTOR_ID      1U
#define SHOOTER_FRIC_RIGHT_MOTOR_ID     2U
#define SHOOTER_FRIC_UP_MOTOR_ID        3U

#define SHOOTER_FRIC_SPEED_KP           15.0f
#define SHOOTER_FRIC_SPEED_KI           0.1f
#define SHOOTER_FRIC_SPEED_KD           0.0f
#define SHOOTER_FILTER_PARAM            0.3f
#define SHOOTER_FRIC_SPEED_OUT_MAX      16000.0f
#define SHOOTER_FRIC_SPEED_INT_MAX      30000.0f

#define PI                         3.1415926535f
//安全参数——>防堵转
#define DJI3508_STALL_CURRENT   8000.0f     //电流指令阈值(满量程 ±16000 的一半)
#define DJI3508_STALL_SPEED     5.0f        //rad/s，低于此值视为转子不转
#define DJI3508_STALL_CNT       150U        //持续 150ms 判定堵转（锁存，不自动解除）

extern motor_t DJI3508[3];

void DJIMotorInit(void);
void DJI3508Motor_ParaHandle(motor_t *mot, uint8_t adata[]);
void DJI3508Control(void);
void DJI3508Send(QueueHandle_t can_tx_queue);
void DJI3508Release(void);
void DJI3508_Judge(void);
/* 堵转判据当前是否仍在累计（复位复核用） */
bool DJI3508_StallPending(int idx);

#endif
