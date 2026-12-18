#include "can.h"
#include "system.h"
#include "fdcan.h"
#include "portmacro.h"
#include "task.h"
#include "DJI3508.h"
#include "DM4310.h"
#include "DM6006.h"
#include "DM4310_pitch.h"

#include <string.h>

#define CAN_RECOVER_COOLDOWN_MS  100U

/* 内部辅助函数（原先误放在 can.h 里声明为 static，导致每个包含者都出现"已声明未定义"） */
static void CAN_Register(void);
static void CAN_QueueInit(void);
static void CAN_Queueset(void);
static void CAN_Driver(void);
static void CAN_ConfigFilters(FDCAN_HandleTypeDef *hfdcan, const CAN_Fliter_t *tbl, uint32_t num);
static void CAN_Fliter(FDCAN_HandleTypeDef *hfdcan);

CAN_TxFrame_t     CAN_TxFrame[CAN_COUNT];
CAN_Instance_t   CAN_Instance[CAN_COUNT];
QueueSetHandle_t        CAN_Queue = NULL;

volatile uint32_t g_can_start_error = 0U;

/* 每路总线上一次 bus-off 恢复的时刻，0 表示当前不在 bus-off */
static TickType_t s_can_recover_tick[CAN_COUNT];

void CANInit(void)
{
    CAN_Register();
    CAN_Driver();
}

static void CAN_Register(void)
{
    memset(CAN_Instance, 0, sizeof(CAN_Instance));

    CAN_Instance[0].can = &hfdcan1;
    CAN_Instance[0].rx_fifo = FDCAN_RX_FIFO0;
    
    CAN_Instance[1].can = &hfdcan2;
    CAN_Instance[1].rx_fifo = FDCAN_RX_FIFO1;

    CAN_Instance[2].can = &hfdcan3;
    CAN_Instance[2].rx_fifo = FDCAN_RX_FIFO1;

    CAN_QueueInit();
    CAN_Queueset();
}

static void CAN_QueueInit(void)
{
    for (uint32_t i = 0U; i < CAN_COUNT; ++i) 
    {
        CAN_Instance[i].tx_queue = xQueueCreate((UBaseType_t)CAN_LENGTH, sizeof(CAN_TxFrame_t));
        configASSERT(CAN_Instance[i].tx_queue != NULL);
    }
}

static void CAN_Queueset(void)
{
    CAN_Queue = xQueueCreateSet((UBaseType_t)CAN_COUNT * (UBaseType_t)CAN_LENGTH);
    configASSERT(CAN_Queue != NULL);

    for (uint8_t i = 0U; i < CAN_COUNT; ++i) 
    {
        configASSERT(xQueueAddToSet(CAN_Instance[i].tx_queue, CAN_Queue) == pdPASS);
    }
}

static void CAN_Driver(void)
{
    CAN_Fliter(&hfdcan1);
    CAN_Fliter(&hfdcan2);
    CAN_Fliter(&hfdcan3);

    HAL_NVIC_SetPriority(FDCAN1_IT0_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
    HAL_NVIC_SetPriority(FDCAN2_IT1_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(FDCAN2_IT1_IRQn);
    HAL_NVIC_SetPriority(FDCAN3_IT1_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(FDCAN3_IT1_IRQn);

    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) { ++g_can_start_error; }
    if (HAL_FDCAN_Start(&hfdcan2) != HAL_OK) { ++g_can_start_error; }
    if (HAL_FDCAN_Start(&hfdcan3) != HAL_OK) { ++g_can_start_error; }

    (void)HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
    (void)HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO1_NEW_MESSAGE, 0);
    (void)HAL_FDCAN_ActivateNotification(&hfdcan3, FDCAN_IT_RX_FIFO1_NEW_MESSAGE, 0);
}

static void CAN_ConfigFilters(FDCAN_HandleTypeDef *hfdcan, const CAN_Fliter_t *tbl, uint32_t num)
{
    for (uint32_t i = 0U; i < num; ++i)
    {
        FDCAN_FilterTypeDef f = {
            .IdType       = tbl[i].type,
            .FilterIndex  = tbl[i].index,
            .FilterType   = FDCAN_FILTER_MASK,
            .FilterConfig = tbl[i].fifo,
            .FilterID1    = tbl[i].id,
            .FilterID2    = tbl[i].mask,
        };

        (void)HAL_FDCAN_ConfigFilter(hfdcan, &f);
    }
}

static void CAN_Fliter(FDCAN_HandleTypeDef *hfdcan)
{

   if( hfdcan == &hfdcan1 )
   {
    static const CAN_Fliter_t can1_filters[] = {
        { 0U, GIMBAL_PITCH_FEEDBACK_ID, (GIMBAL_PITCH_MOTOR_MASK & 0x7FFU), FDCAN_FILTER_TO_RXFIFO0, FDCAN_STANDARD_ID },
    };
    CAN_ConfigFilters(hfdcan, can1_filters, sizeof(can1_filters) / sizeof(can1_filters[0]));
    (void)HAL_FDCAN_ConfigFifoWatermark(hfdcan, FDCAN_CFG_RX_FIFO0, 1U);
   }

   if( hfdcan == &hfdcan2 )
   {
    static const CAN_Fliter_t can2_filters[] = {
        { 0U, SHOOTER_FRIC_TX_ID, SHOOTER_FRIC_MASK, FDCAN_FILTER_TO_RXFIFO1, FDCAN_STANDARD_ID },
    };
    CAN_ConfigFilters(hfdcan, can2_filters, sizeof(can2_filters) / sizeof(can2_filters[0]));
    (void)HAL_FDCAN_ConfigFifoWatermark(hfdcan, FDCAN_CFG_RX_FIFO1, 1U);
    }

   if( hfdcan == &hfdcan3 )
   {
    static const CAN_Fliter_t can3_filters[] = {
        { 0U, GIMBAL_YAW_FEEDBACK_ID,  (GIMBAL_YAW_MOTOR_MASK & 0x7FFU), FDCAN_FILTER_TO_RXFIFO1, FDCAN_STANDARD_ID },     //DM6006电机
        { 1U, DIAL_FEEDBACK_ID, (DIAL_MASK & 0x7FFU), FDCAN_FILTER_TO_RXFIFO1, FDCAN_STANDARD_ID },                        //DM4310电机   
    };
    CAN_ConfigFilters(hfdcan, can3_filters, sizeof(can3_filters) / sizeof(can3_filters[0]));
    (void)HAL_FDCAN_ConfigFifoWatermark(hfdcan, FDCAN_CFG_RX_FIFO1, 1U);
   }
  
    HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
}

/* bus-off 恢复：CAN1 上只有 MG6012 一个节点，电机未上电/未初始化时周期帧没有 ACK，
 * TEC 很快到 255 进入 bus-off（自动重传同样会失败，也会累计 TEC）。
 * 这里按 100ms 冷却做 Stop/Start，电机就绪后自动恢复通信；
 * 滤波器配置在消息 RAM 里，Stop/Start 不会丢，不需要重新配。 */
static void CAN_RecoverBusOff(void)
{
    const TickType_t now = xTaskGetTickCount();

    for (uint32_t i = 0U; i < CAN_COUNT; ++i)
    {
        FDCAN_ProtocolStatusTypeDef status;

        if (CAN_Instance[i].can == NULL)
        {
            continue;
        }
        if (HAL_FDCAN_GetProtocolStatus(CAN_Instance[i].can, &status) != HAL_OK)
        {
            continue;
        }

        if (status.BusOff == 0U)
        {
            s_can_recover_tick[i] = 0U;
            continue;
        }
        if ((s_can_recover_tick[i] != 0U) &&
            ((TickType_t)(now - s_can_recover_tick[i]) < pdMS_TO_TICKS(CAN_RECOVER_COOLDOWN_MS)))
        {
            continue;
        }

        s_can_recover_tick[i] = now;
        (void)HAL_FDCAN_Stop(CAN_Instance[i].can);
        (void)HAL_FDCAN_Start(CAN_Instance[i].can);
    }
}

void CAN_Tx(void)
{
    CAN_TxFrame_t frame;

    if (CAN_Queue == NULL)
    {
        return;
    }

    CAN_RecoverBusOff();

    QueueSetMemberHandle_t ready = xQueueSelectFromSet(CAN_Queue, pdMS_TO_TICKS(TASK_TRANSMIT_PERIOD_MS));

    while (ready != NULL) 
    {
        if (xQueueReceive(ready, &frame, 0U) == pdPASS) 
        {
            /* 生产者（电机发送函数）通常只填 id/data，控制器按出队的队列反查 */
            if (frame.can == NULL)
            {
                for (uint32_t i = 0U; i < CAN_COUNT; ++i)
                {
                    if (ready == CAN_Instance[i].tx_queue)
                    {
                        frame.can = CAN_Instance[i].can;
                        break;
                    }
                }
            }
            (void)Send_Data(frame.can, frame.id, frame.data, frame.dlc, frame.is_extended);
        }
        ready = xQueueSelectFromSet(CAN_Queue, 0U);
    }
}

bool Send_Data(FDCAN_HandleTypeDef *can, uint32_t id, const uint8_t *data, uint8_t dlc, uint8_t is_extended)
{
    FDCAN_TxHeaderTypeDef hdr = {0};

    if (can == NULL || data == NULL || dlc > 8U) {
        return false;
    }

    hdr.Identifier          = id;
    hdr.IdType              = (is_extended != 0U) ? FDCAN_EXTENDED_ID
                                                  : FDCAN_STANDARD_ID;
    hdr.TxFrameType         = FDCAN_DATA_FRAME;
    hdr.DataLength          = (uint32_t)dlc;   /* 经典 CAN：DLC 数值 = 字节数 */
    hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    hdr.BitRateSwitch       = FDCAN_BRS_OFF;
    hdr.FDFormat            = FDCAN_CLASSIC_CAN;
    hdr.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    hdr.MessageMarker       = 0U;

    return (HAL_FDCAN_AddMessageToTxFifoQ(can, &hdr, (uint8_t *)data) == HAL_OK);
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  FDCAN_RxHeaderTypeDef RxHeader;
  uint8_t aData[8];
  
  if (hfdcan != &hfdcan1) return;
  if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U) return;
    
  while (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, aData) == HAL_OK)
  {
    if (RxHeader.IdType == FDCAN_STANDARD_ID &&
        RxHeader.RxFrameType == FDCAN_DATA_FRAME &&
        RxHeader.DataLength == FDCAN_DLC_BYTES_8)
    {
        Can1Received_infoHandle(RxHeader.Identifier, aData);
    }
  }
}

void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs)
{
    FDCAN_RxHeaderTypeDef RxHeader;
    uint8_t aData[8];

    if ((RxFifo1ITs & FDCAN_IT_RX_FIFO1_NEW_MESSAGE) == 0U) return;

    while (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO1, &RxHeader, aData) == HAL_OK)
    {
        if (RxHeader.RxFrameType != FDCAN_DATA_FRAME ||
            RxHeader.DataLength != FDCAN_DLC_BYTES_8) continue;
        if (hfdcan == &hfdcan2)
        {
            if (RxHeader.IdType == FDCAN_STANDARD_ID)
            {
                Can2Received_infoHandle(RxHeader.Identifier, aData);
            }
        }
        else if (hfdcan == &hfdcan3)
        {
            if (RxHeader.IdType == FDCAN_STANDARD_ID)
            {
                Can3Received_infoHandle(RxHeader.Identifier, aData);
            }
        }
    }
}

//CAN1: independent pitch DM4310
void Can1Received_infoHandle(uint32_t stdid, uint8_t adata[])
{
  if (adata == NULL) return;

  if (stdid == GIMBAL_PITCH_FEEDBACK_ID) 
  {
      DM4310_PitchReceive(adata);
      return;
  }
}   

//CAN2处理3个DJI电机
void Can2Received_infoHandle(uint32_t stdid, uint8_t adata[])
{
  if (adata == NULL) return;

  if (stdid >= (SHOOTER_FRIC_TX_ID + SHOOTER_FRIC_LEFT_MOTOR_ID) &&
      stdid <= (SHOOTER_FRIC_TX_ID + SHOOTER_FRIC_UP_MOTOR_ID) )
  {
      uint8_t motor_idx = (uint8_t)(stdid - SHOOTER_FRIC_TX_ID - 1U); //计算结构体下标
      DJI3508Motor_ParaHandle(&DJI3508[motor_idx], adata);
      return;
  }
}   

//CAN3处理DM4310和DM6006
void Can3Received_infoHandle(uint32_t stdid, uint8_t adata[])
{
  if (adata == NULL) return;

  if (stdid == DIAL_FEEDBACK_ID) //DM4310
  {
      DM4310Motor_ParaHandle(&DM4310, adata);
      return;
  }
  if (stdid == GIMBAL_YAW_FEEDBACK_ID) //DM6006
  {
      DM6006Motor_ParaHandle(&DM6006, adata);
      return;
  }
}   