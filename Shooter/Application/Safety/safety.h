#ifndef _SAFETY_H_
#define _SAFETY_H_

#include <stdint.h>
#include <stdbool.h>
#include "Remote_Control.h"

/*
 * 统一安全管理：故障检测 -> 故障锁存 -> 安全停止 -> 人工排障
 *              -> STOP 档(S1、S2 双上) -> B 键新按下沿 -> 故障复核 -> 仍 LOCKED -> 重新解锁
 *
 * 锁存只存在本模块里：电机结构体的 protect 位被 Motor_ResetRuntime() 清掉，
 * 不影响这里的历史故障；故障条件消失也不会自动解除，只有 Safety_TryReset() 能清除。
 *
 * 两级安全域：
 *   发射机构域（三路摩擦轮 + 拨盘 + CAN1/CAN3）：任一故障 -> 摩擦轮受控制动、拨盘失能，云台照常
 *   全车域（遥控器失联 + Pitch + CAN2 总线）：任一故障 -> 发射机构 + Pitch 全部安全停止
 *   全车域故障同时也要求发射机构停止。新车没有 Yaw，Yaw 不参与这里的判断。
 */

/* ---- 对外故障码（Safety_GetFaultCode） ---- */
#define SAFETY_FAULT_FRIC_LEFT      (1UL << 0)
#define SAFETY_FAULT_FRIC_RIGHT     (1UL << 1)
#define SAFETY_FAULT_FRIC_UP        (1UL << 2)
#define SAFETY_FAULT_DIAL           (1UL << 3)
#define SAFETY_FAULT_PITCH          (1UL << 4)
#define SAFETY_FAULT_CAN            (1UL << 5)
#define SAFETY_FAULT_REMOTE         (1UL << 6)

/* ---- 故障来源明细（Safety_GetFaultDetail / Safety_GetResetBlockers） ---- */
#define SAFETY_DETAIL_FRIC_STALL_L    (1UL << 0)
#define SAFETY_DETAIL_FRIC_STALL_R    (1UL << 1)
#define SAFETY_DETAIL_FRIC_STALL_U    (1UL << 2)
#define SAFETY_DETAIL_DIAL_OVERSPEED  (1UL << 3)
#define SAFETY_DETAIL_PITCH_OVERSPEED (1UL << 4)
#define SAFETY_DETAIL_PITCH_STALL     (1UL << 5)
#define SAFETY_DETAIL_PITCH_RANGE     (1UL << 6)   /* 保留位：pitch 已取消绝对限位，固件不再置位 */
#define SAFETY_DETAIL_FB_FRIC_L       (1UL << 7)   /* 反馈超时（曾在线后丢失） */
#define SAFETY_DETAIL_FB_FRIC_R       (1UL << 8)
#define SAFETY_DETAIL_FB_FRIC_U       (1UL << 9)
#define SAFETY_DETAIL_FB_DIAL         (1UL << 10)
#define SAFETY_DETAIL_FB_PITCH        (1UL << 11)
#define SAFETY_DETAIL_CAN1_TX         (1UL << 12)  /* 连续发送失败（队列满或 TX FIFO 拒收） */
#define SAFETY_DETAIL_CAN2_TX         (1UL << 13)
#define SAFETY_DETAIL_CAN1_BUSOFF     (1UL << 14)
#define SAFETY_DETAIL_CAN2_BUSOFF     (1UL << 15)
#define SAFETY_DETAIL_CAN3_TX         (1UL << 19)  /* CAN3(CAN-FD 拨盘总线) 连续发送失败 */
#define SAFETY_DETAIL_CAN3_BUSOFF     (1UL << 20)
#define SAFETY_DETAIL_REMOTE_LOST     (1UL << 16)
/* 以下两位只出现在复位阻塞原因里：达妙反馈帧报告的故障码 >= 0x8 */
#define SAFETY_DETAIL_DM_ERR_DIAL     (1UL << 17)
#define SAFETY_DETAIL_DM_ERR_PITCH    (1UL << 18)

#define SAFETY_DOMAIN_VEHICLE_MASK  (SAFETY_DETAIL_PITCH_OVERSPEED | SAFETY_DETAIL_PITCH_STALL | \
                                     SAFETY_DETAIL_PITCH_RANGE | SAFETY_DETAIL_FB_PITCH |        \
                                     SAFETY_DETAIL_CAN2_TX | SAFETY_DETAIL_CAN2_BUSOFF |         \
                                     SAFETY_DETAIL_REMOTE_LOST)

/* ---- 判据参数 ---- */
#define SAFETY_FB_TIMEOUT_MS        50U     /* 已在线电机连续 50ms 没有新反馈 -> 通信故障 */
#define SAFETY_CAN_TX_FAIL_LIMIT    20U     /* 同一路总线连续 20 次发送失败 -> 通信故障；单帧失败不算 */
#define SAFETY_DM_ERR_FAULT_MIN     0x8U    /* 达妙反馈 data[0] 高 4 位 >= 8 为电机自身故障 */
#define SAFETY_CAN_BUS_COUNT        3U

void Safety_Init(void);
/* DecisionTask 每 1ms：电机 Judge 之后、StateUpdate 之前调用 */
void Safety_Update(void);

bool     Safety_IsLocked(void);
uint32_t Safety_GetFaultCode(void);
uint32_t Safety_GetFaultDetail(void);
bool     Safety_ShooterStopRequired(void);
bool     Safety_VehicleStopRequired(void);
/* 复位成功后，直到观察到 armed==0 之前都不允许运动 */
bool     Safety_RearmRequired(void);

/*
 * 每个 StateUpdate 周期都要调用（内部跟踪 STOP 与 B 键边沿）。
 * 只有同时满足：遥控在线、S1/S2 双上、进入双上之后先看到 B 释放、再出现 B 新按下沿、
 * 所有故障条件已消失、相关反馈在线、总线正常，才清除锁存并返回 true。
 * 复位成功不解锁，仍需要重新执行正常解锁流程。
 */
bool     Safety_TryReset(const RC_Ctrl_t *rc);
/* 最近一次被拒绝的复位尝试的阻塞原因（SAFETY_DETAIL_* 位），0 表示无 */
uint32_t Safety_GetResetBlockers(void);

/* 检测方上报：锁存一个或多个 SAFETY_DETAIL_* 位 */
void Safety_Latch(uint32_t detail);
/* 发送结果上报：bus = SYSTEM_CAN1_INDEX / SYSTEM_CAN2_INDEX / SYSTEM_CAN3_INDEX */
void Safety_ReportCanQueueTx(uint32_t bus, bool ok);
void Safety_ReportCanHwTx(uint32_t bus, bool ok);
void Safety_ReportCanBusOff(uint32_t bus, bool bus_off);

#endif
