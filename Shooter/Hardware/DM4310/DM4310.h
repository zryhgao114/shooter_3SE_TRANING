#ifndef _DM4310_H_
#define _DM4310_H_

/* 本头文件用到 motor_t / motor_control_mode / QueueHandle_t，必须自包含 */
#include "motor_init.h"

/*
 * 拨盘（已迁移至 CAN3 = FDCAN3，CAN-FD 1Mbps 仲裁段 + 5Mbps 数据段 BRS）
 *
 * 电机调试助手里是“位置速度模式”（电机端已刷 CAN-FD 固件）：
 *   CAN ID（SlaveID）= 0x08，Master ID = 0x18，均保持不变。
 * 位置速度模式的控制帧/使能帧地址 = 0x100 + CAN ID = 0x108，
 * 8 字节负载是两个小端 float：P_des、V_des（V_des 是最大速度限制）。
 * 反馈帧仍为统一的 MIT 位域格式（8 字节），Master ID = 0x18。
 * CAN3 上所有 TX 帧由 Send_Data 统一按 CAN-FD + BRS 打包；ID/协议/控制算法不变。
 */
#define DIAL_CAN_INDEX          SYSTEM_CAN3_INDEX
#define DIAL_MOTOR_TYPE         MOTOR_DM4310
#define DIAL_CAN_ID             0x08U
#define DIAL_MOTOR_ID           (DIAL_CAN_ID + 0x100U)   /* 位置速度模式帧地址 0x108 */
#define DIAL_FEEDBACK_ID        0x018U
#define DIAL_MASK               0x1FFFFFFFU
#define DIAL_ZERO_POINT         59274U
#define DIAL_DIRECTION           (-1)       /* 拨盘方向反了：目标/反馈坐标整体反向 */
#define DIAL_CONTROL_MODE       MODE_POS_VEL

//PI参数
#define DIAL_PI                 3.1415926535f
#define DIAL_TWO_PI             (2.0f * DIAL_PI)

/*
 * 拨盘电机上位机参数（截图实测）：PMAX = 106.814rad (=17圈)，VMAX=30rad/s，TMAX=10N·m。
 * 反馈位置必须按实际 PMAX 解码：之前代码按 ±12.5 解码，电机实际已转 1.185rad 而
 * realangle 只显示 0.138rad（缩小到约 1/8.5），所以永远不满足到位条件、拨一下就不动。
 */
#define DIAL_P_MIN                  (-106.814f)
#define DIAL_P_MAX                  (106.814f)
#define DIAL_V_MIN                  (-30.0f)
#define DIAL_V_MAX                  (30.0f)
#define DIAL_T_MIN                  (-10.0f)
#define DIAL_T_MAX                  (10.0f)
#define DIAL_KP_MIN                 (0.0f)
#define DIAL_KP_MAX                 (500.0f)
#define DIAL_KD_MIN                 (0.0f)
#define DIAL_KD_MAX                 (5.0f)

//位置环输出的是目标转速(rad/s)
#define DIAL_POS_KP                 20.0f   /* 越大单格转得越快（V_des=KP*剩余角，上限 DIAL_POS_OUT_MAX） */
#define DIAL_POS_KI                 0.0f
#define DIAL_POS_KD                 0.0f
#define DIAL_POS_OUT_MAX            20.0f
#define DIAL_POS_INT_MAX            5.0f
#define DIAL_POS_FILTER_PARAM       0.3f
/* 位置速度模式：V_des 下限/上限（rad/s）；位置环输出直接作为速度限制 */
#define DIAL_POS_VEL_LIMIT_MIN      0.20f

//速度环输出的是力矩(N·m)
#define DIAL_SPEED_KP               2.0f
#define DIAL_SPEED_KI               0.2f
#define DIAL_SPEED_KD               0.0f
#define DIAL_SPEED_OUT_MAX          10.0f
#define DIAL_SPEED_INT_MAX          50.0f
#define DIAL_SPEED_FILTER_PARAM     0.3f
#

/*
 * 安全参数——>只保留疯转保护（拨盘是位置速度模式）
 * 位置速度模式由电机内部位置环/过载保护负责堵转；外部只用实际转速判定飞车。
 * 起步/换向阶段实际转速本来就低，用“低速+位置误差”判堵转会反复误触发 PROTECT。
 */
#define DM4310_OVER_RATIO       1.5f                            //正常指令上限的倍数
#define DM4310_OVER_CNT         50U                             //持续 50ms 判定疯转（锁存）

extern motor_t DM4310;

void DM4310_MotorInit(motor_t *mot);
void DM4310Motor_ParaHandle(motor_t *mot, uint8_t adata[]);
void DM4310Control(void);
/* 把角度折回拨盘实际 PMAX 范围 [-106.814, +106.814]（超过上界减 2*PMAX） */
float DM4310WrapPosition(float angle);
void DM4310Enable(QueueHandle_t can_tx_queue);
void DM4310Send(QueueHandle_t can_tx_queue);
void DM4310Release(void);
void DM4310_Judge(void);
/* 疯转判据当前是否仍在累计（复位复核用） */
bool DM4310_OverspeedPending(void);

#endif
