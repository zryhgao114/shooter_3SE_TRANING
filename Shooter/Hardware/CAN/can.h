#ifndef _CAN_H_
#define _CAN_H_

#include <stdint.h>
#include <stdbool.h>

/* FreeRTOS.h 必须先于 queue.h / task.h / list.h 包含，否则 FreeRTOS 会直接 #error */
#include "FreeRTOS.h"
#include "queue.h"
#include "fdcan.h"

#define CAN_COUNT         3U
#define CAN_LENGTH        8U
#define CAN_DLC           8U

typedef struct 
{
    FDCAN_HandleTypeDef *can;      // 发送控制器；生产者可留 NULL，由 CAN_Tx 按队列自动补全 //
    uint32_t              id;
    uint8_t          data[8];
    uint8_t              dlc;
    uint8_t      is_extended;   // 0: 标准帧(DJI), 1: 扩展帧(DM/LK) //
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

/* 对外接口。静态辅助函数只在 can.c 内部声明，避免每个包含者都产生无定义的 static 函数 */
void CANInit(void);
void CAN_Tx(void);
bool Send_Data(FDCAN_HandleTypeDef *can, uint32_t id, const uint8_t *data, uint8_t dlc, uint8_t is_extended);
void Can1Received_infoHandle(uint32_t stdid, uint8_t adata[]);
void Can2Received_infoHandle(uint32_t stdid, uint8_t adata[]);
void Can3Received_infoHandle(uint32_t stdid, uint8_t adata[]);

#endif
