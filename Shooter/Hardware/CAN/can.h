#ifndef _CAN_H_
#define _CAN_H_

#include <stdint.h>
#include <stdbool.h>

/* FreeRTOS.h 必须先于 queue.h / task.h / list.h 包含，否则 FreeRTOS 会直接 #error */
#include "FreeRTOS.h"
#include "queue.h"
#include "fdcan.h"

/*
 * 当前硬件总线拓扑（三条总线）：
 *   CAN1 (FDCAN1, index 0, RX FIFO0, 经典 CAN 1Mbps) :
 *        云台 yaw DM6006 (0x07 / 0x17) + 摩擦轮 DJI3508 x3 (0x200 / 0x201~0x203)
 *   CAN2 (FDCAN2, index 1, RX FIFO1, 经典 CAN 1Mbps) :
 *        云台 pitch DM4310 (MIT 帧 0x06 / 反馈 0x16)
 *   CAN3 (FDCAN3, index 2, RX FIFO1, CAN-FD 1Mbps 仲裁段 + 5Mbps 数据段 BRS) :
 *        拨盘 DM4310 (位置速度帧 0x108 / 反馈 0x18)，电机端为 FD_BRS 固件
 * 两个 DM4310 模式不同：pitch 是 MIT 模式（配置的 CAN ID=0x06，MIT 帧 ID 直接用 0x06，
 * 位域负载）；拨盘是位置速度模式（配置的 CAN ID=0x08，控制帧地址 0x100+0x08=0x108，
 * 负载 float P_des + float V_des）。两者反馈都是 MIT 位域格式，Master ID 0x16/0x18。
 * 各总线帧格式独立：CAN1/CAN2 仍发经典帧，只有 CAN3 发 FD_BRS 帧
 * （Send_Data 按控制器区分，不因 CAN3 改成 FD 而影响 CAN1/CAN2）。
 */
#define CAN_COUNT         3U
#define CAN_LENGTH        8U
#define CAN_DLC           8U

typedef struct 
{
    FDCAN_HandleTypeDef *can;      // 发送控制器；生产者可留 NULL，由 CAN_Tx 按队列自动补全 //
    uint32_t              id;
    uint8_t          data[8];
    uint8_t              dlc;
    uint8_t      is_extended;   // 0: 标准帧(DM/DJI), 1: 扩展帧 //
} CAN_TxFrame_t;

typedef struct 
{
    uint32_t index;      // 过滤器元素序号，实例内唯一 //
    uint32_t id;         // 期望 ID //
    uint32_t mask;       // 掩码：1=必须匹配 //
    uint32_t fifo;       // FDCAN_FILTER_TO_RXFIFO0 / 1 / REJECT //
    uint32_t type;       // FDCAN_STANDARD_ID / FDCAN_EXTENDED_ID //
} CAN_Fliter_t;

typedef struct 
{
    FDCAN_HandleTypeDef *can;
    uint32_t             rx_fifo;
    QueueHandle_t        tx_queue;
} CAN_Instance_t;

/* CAN 子系统的全局对象：定义在 can.c，使用者在 can.h 里取 */
extern CAN_Instance_t CAN_Instance[CAN_COUNT];
extern QueueSetHandle_t CAN_Queue;
extern volatile uint32_t g_can_start_error;
/* 调试：最近一次被当作 pitch 反馈接收的实际 CAN ID（正常应为 0x16） */
extern volatile uint32_t g_can2_pitch_rx_id;

/* 对外接口。静态辅助函数只在 can.c 内部声明，避免每个包含者都产生无定义的 static 函数 */
void CANInit(void);
void CAN_Tx(void);
bool Send_Data(FDCAN_HandleTypeDef *can, uint32_t id, const uint8_t *data, uint8_t dlc, uint8_t is_extended);
void Can1Received_infoHandle(uint32_t stdid, uint8_t adata[]);
void Can2Received_infoHandle(uint32_t stdid, uint8_t adata[]);
void Can3Received_infoHandle(uint32_t stdid, uint8_t adata[]);

#endif
