#include "can.h"
#include "system.h"
#include "fdcan.h"
#include "portmacro.h"
#include "task.h"
#include "DJI3508.h"
#include "DM4310.h"
#include "DM6006.h"
#include "DM4310_pitch.h"
#include "safety.h"

#include <string.h>

#define CAN_RECOVER_COOLDOWN_MS  100U
#define CAN_TX_ALL_BUFFERS       0xFFFFFFFFU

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
volatile uint32_t g_can2_pitch_rx_id = 0U;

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

    /* CAN1：yaw DM6006 + 3 个摩擦轮 DJI3508，接收走 FIFO0 */
    CAN_Instance[SYSTEM_CAN1_INDEX].can = &hfdcan1;
    CAN_Instance[SYSTEM_CAN1_INDEX].rx_fifo = FDCAN_RX_FIFO0;

    /* CAN2：pitch DM4310，接收走 FIFO1 */
    CAN_Instance[SYSTEM_CAN2_INDEX].can = &hfdcan2;
    CAN_Instance[SYSTEM_CAN2_INDEX].rx_fifo = FDCAN_RX_FIFO1;

    /* CAN3（FDCAN3，CAN-FD 1M/5M BRS）：拨盘 DM4310，接收走 FIFO1 */
    CAN_Instance[SYSTEM_CAN3_INDEX].can = &hfdcan3;
    CAN_Instance[SYSTEM_CAN3_INDEX].rx_fifo = FDCAN_RX_FIFO1;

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
    /* CAN1：yaw DM6006 反馈 0x17 + 3 个摩擦轮 0x201~0x203，统一进 FIFO0。
     * StdFiltersNbr 必须 >= 2（见 Core/Src/fdcan.c）。 */
    static const CAN_Fliter_t can1_filters[] = {
        { 0U, GIMBAL_YAW_FEEDBACK_ID, (GIMBAL_YAW_MOTOR_MASK & 0x7FFU), FDCAN_FILTER_TO_RXFIFO0, FDCAN_STANDARD_ID },     //DM6006 yaw
        { 1U, SHOOTER_FRIC_TX_ID, (SHOOTER_FRIC_MASK & 0x7FFU), FDCAN_FILTER_TO_RXFIFO0, FDCAN_STANDARD_ID },
    };
    CAN_ConfigFilters(hfdcan, can1_filters, sizeof(can1_filters) / sizeof(can1_filters[0]));
    (void)HAL_FDCAN_ConfigFifoWatermark(hfdcan, FDCAN_CFG_RX_FIFO0, 1U);
   }

   if( hfdcan == &hfdcan2 )
   {
    /* CAN2：拨盘已迁移到 CAN3，只剩 pitch DM4310 反馈 0x16，进 FIFO1。
     * fdcan.c 里 StdFiltersNbr 仍为 2，只是多分配一个滤波器槽位，RAM 布局不变。 */
    static const CAN_Fliter_t can2_filters[] = {
        { 0U, GIMBAL_PITCH_FEEDBACK_ID, (GIMBAL_PITCH_MOTOR_MASK & 0x7FFU), FDCAN_FILTER_TO_RXFIFO1, FDCAN_STANDARD_ID },   //DM4310 pitch
    };
    CAN_ConfigFilters(hfdcan, can2_filters, sizeof(can2_filters) / sizeof(can2_filters[0]));
    (void)HAL_FDCAN_ConfigFifoWatermark(hfdcan, FDCAN_CFG_RX_FIFO1, 1U);
   }

   if( hfdcan == &hfdcan3 )
   {
    /* CAN3（CAN-FD）：仅拨盘 DM4310，反馈 0x18，进 FIFO1。
     * 未匹配报文一律拒绝（CAN2 的 pitch 才需要 Master ID 兜底）。 */
    static const CAN_Fliter_t can3_filters[] = {
        { 0U, DIAL_FEEDBACK_ID, (DIAL_MASK & 0x7FFU), FDCAN_FILTER_TO_RXFIFO1, FDCAN_STANDARD_ID },   //DM4310拨盘
    };
    CAN_ConfigFilters(hfdcan, can3_filters, sizeof(can3_filters) / sizeof(can3_filters[0]));
    (void)HAL_FDCAN_ConfigFifoWatermark(hfdcan, FDCAN_CFG_RX_FIFO1, 1U);
   }

    if (hfdcan == &hfdcan2)
    {
        /* CAN2 只有 pitch：未匹配的也收进 FIFO1，兜底兼容 Master ID 不是 0x16 的情况
         * （回调里再按反馈字节低 4 位的电机 ID 认领，见 Can2Received_infoHandle）。
         * CAN3 走下面的 REJECT 分支：拨盘反馈 ID 固定 0x18，不需要兜底。 */
        HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_ACCEPT_IN_RX_FIFO1, FDCAN_REJECT,
                                     FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
    }
    else
    {
        HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
    }
}

/* bus-off 恢复：电机未上电/未初始化时周期帧没有 ACK，
 * TEC 很快到 255 进入 bus-off（自动重传同样会失败，也会累计 TEC）。
 * 这里按 100ms 冷却做 Stop/Start，电机就绪后自动恢复通信；
 * 滤波器配置在消息 RAM 里，Stop/Start 不会丢，不需要重新配。
 * 通信恢复不等于允许运动：bus-off 状态上报给 Safety，总线建立过通信后会锁存故障；
 * 重启前取消 TX FIFO 里积压的旧帧，避免恢复瞬间发出故障前的旧控制量。 */
static uint32_t CAN_RecoverBusOff(void)
{
    const TickType_t now = xTaskGetTickCount();
    uint32_t recovering = 0U;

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

        Safety_ReportCanBusOff(i, status.BusOff != 0U);
        if (status.BusOff == 0U)
        {
            s_can_recover_tick[i] = 0U;
            continue;
        }
        recovering |= (1UL << i);
        if ((s_can_recover_tick[i] != 0U) &&
            ((TickType_t)(now - s_can_recover_tick[i]) < pdMS_TO_TICKS(CAN_RECOVER_COOLDOWN_MS)))
        {
            continue;
        }

        s_can_recover_tick[i] = now;
        (void)HAL_FDCAN_AbortTxRequest(CAN_Instance[i].can, CAN_TX_ALL_BUFFERS);
        (void)HAL_FDCAN_Stop(CAN_Instance[i].can);
        (void)HAL_FDCAN_Start(CAN_Instance[i].can);
    }
    return recovering;
}

void CAN_Tx(void)
{
    CAN_TxFrame_t frame;

    if (CAN_Queue == NULL)
    {
        return;
    }

    const uint32_t recovering = CAN_RecoverBusOff();

    QueueSetMemberHandle_t ready = xQueueSelectFromSet(CAN_Queue, pdMS_TO_TICKS(TASK_TRANSMIT_PERIOD_MS));

    while (ready != NULL) 
    {
        if (xQueueReceive(ready, &frame, 0U) == pdPASS) 
        {
            /* 生产者（电机发送函数）通常只填 id/data，控制器按出队的队列反查 */
            uint32_t bus = CAN_COUNT;
            for (uint32_t i = 0U; i < CAN_COUNT; ++i)
            {
                if (ready == CAN_Instance[i].tx_queue)
                {
                    bus = i;
                    break;
                }
            }
            /* Drain through the queue set so pre-recovery commands cannot be replayed. */
            if (bus >= CAN_COUNT || (recovering & (1UL << bus)) == 0U)
            {
                if (frame.can == NULL && bus < CAN_COUNT)
                {
                    frame.can = CAN_Instance[bus].can;
                }
                const bool ok = Send_Data(frame.can, frame.id, frame.data, frame.dlc, frame.is_extended);
                if (bus < CAN_COUNT)
                {
                    Safety_ReportCanHwTx(bus, ok);
                }
            }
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
    hdr.DataLength          = (uint32_t)dlc;   /* DLC<=8 时经典帧与 CAN-FD 帧的 DLC 编码一致 */
    hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    /* 帧格式按总线区分：CAN3 是 CAN-FD(FD_BRS) 总线，拨盘电机端固件只收 FD 帧；
     * CAN1/CAN2 保持经典 CAN，不受 CAN3 影响。 */
    if (can == &hfdcan3)
    {
        hdr.FDFormat      = FDCAN_FD_CAN;
        hdr.BitRateSwitch = FDCAN_BRS_ON;
    }
    else
    {
        hdr.FDFormat      = FDCAN_CLASSIC_CAN;
        hdr.BitRateSwitch = FDCAN_BRS_OFF;
    }
    hdr.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    hdr.MessageMarker       = 0U;

    return (HAL_FDCAN_AddMessageToTxFifoQ(can, &hdr, (uint8_t *)data) == HAL_OK);
}

/* CAN1 接收 FIFO0：yaw DM6006 + 摩擦轮 DJI3508 */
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

/* CAN2/CAN3 接收 FIFO1：CAN2 -> pitch DM4310；CAN3(CAN-FD) -> 拨盘 DM4310 */
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs)
{
    FDCAN_RxHeaderTypeDef RxHeader;
    uint8_t aData[8];

    if ((hfdcan != &hfdcan2) && (hfdcan != &hfdcan3)) return;
    if ((RxFifo1ITs & FDCAN_IT_RX_FIFO1_NEW_MESSAGE) == 0U) return;

    while (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO1, &RxHeader, aData) == HAL_OK)
    {
        /* 拨盘反馈是 8 字节 CAN-FD 帧：DLC<=8 的编码与经典帧一致，按长度过滤即可 */
        if (RxHeader.IdType == FDCAN_STANDARD_ID &&
            RxHeader.RxFrameType == FDCAN_DATA_FRAME &&
            RxHeader.DataLength == FDCAN_DLC_BYTES_8)
        {
            if (hfdcan == &hfdcan3)
            {
                Can3Received_infoHandle(RxHeader.Identifier, aData);
            }
            else
            {
                Can2Received_infoHandle(RxHeader.Identifier, aData);
            }
        }
    }
}

//CAN1处理yaw DM6006和3个DJI摩擦轮
void Can1Received_infoHandle(uint32_t stdid, uint8_t adata[])
{
  if (adata == NULL) return;

  if (stdid == GIMBAL_YAW_FEEDBACK_ID) //DM6006 yaw
  {
      DM6006Motor_ParaHandle(&DM6006, adata);
      return;
  }
  if (stdid >= (SHOOTER_FRIC_TX_ID + SHOOTER_FRIC_LEFT_MOTOR_ID) &&
      stdid <= (SHOOTER_FRIC_TX_ID + SHOOTER_FRIC_UP_MOTOR_ID) )
  {
      uint8_t motor_idx = (uint8_t)(stdid - SHOOTER_FRIC_TX_ID - 1U); //计算结构体下标
      DJI3508Motor_ParaHandle(&DJI3508[motor_idx], adata);
      return;
  }
}   

//CAN3(CAN-FD)处理DM4310拨盘：反馈 0x18，协议/解析与迁移前完全一致
void Can3Received_infoHandle(uint32_t stdid, uint8_t adata[])
{
  if (adata == NULL) return;

  if (stdid == DIAL_FEEDBACK_ID) //DM4310拨盘
  {
      DM4310Motor_ParaHandle(&DM4310, adata);
  }
}

//CAN2只处理DM4310 pitch（拨盘已迁移至 CAN3）
void Can2Received_infoHandle(uint32_t stdid, uint8_t adata[])
{
  if (adata == NULL) return;

  if (stdid == GIMBAL_PITCH_FEEDBACK_ID ||
      (adata[0] & 0x0FU) == (GIMBAL_PITCH_MOTOR_ID & 0x0FU)) //DM4310 pitch（含 Master ID 兜底）
  {
      g_can2_pitch_rx_id = stdid;
      DM4310_PitchParaHandle(&DM4310_Pitch, adata);
      return;
  }
}   
