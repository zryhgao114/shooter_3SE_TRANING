#include "Remote_Control.h"
#include "main.h"
#include "usart.h"
#include "FreeRTOS.h"
#include <string.h>

/* DMA1 访问不到 DTCM(0x20000000)，所以接收缓冲固定放在 AXI SRAM(0x2404C000)；
 * 32 字节对齐以便 D-Cache 按行失效。 */
#define RC_DMA_BUF_SIZE 64U
static uint8_t rc_dma_buf[RC_DMA_BUF_SIZE]
    __attribute__((section(".bss.ARM.__at_0x2404C000"), aligned(32)));

RC_Ctrl_t rc_ctrl;
static volatile uint32_t rc_last_frame_tick;
static uint8_t rc_arm_ready;

static void RemoteStartRx(void)
{
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart5, rc_dma_buf, RC_DMA_BUF_SIZE) == HAL_OK)
    {
        __HAL_DMA_DISABLE_IT(huart5.hdmarx, DMA_IT_HT);
    }
}

/* DR16 原始开关值：1=上，3=中，2=下；
 * 项目逻辑值：1=上，2=中，3=下。这里只交换中/下，上档保持 1。 */
static uint8_t RC_NormalizeSwitch(uint8_t raw)
{
    if (raw == 3U) return 2U;
    if (raw == 2U) return 3U;
    return raw;
}

static bool RemoteDecode(const uint8_t *d, RC_Ctrl_t *out)
{
    const int16_t ch0 = (int16_t)(((d[0] | (d[1] << 8)) & 0x07FF) - RC_CH_VALUE_OFFSET);
    const int16_t ch1 = (int16_t)((((d[1] >> 3) | (d[2] << 5)) & 0x07FF) - RC_CH_VALUE_OFFSET);
    const int16_t ch2 = (int16_t)((((d[2] >> 6) | (d[3] << 2) | (d[4] << 10)) & 0x07FF) - RC_CH_VALUE_OFFSET);
    const int16_t ch3 = (int16_t)((((d[4] >> 1) | (d[5] << 7)) & 0x07FF) - RC_CH_VALUE_OFFSET);
    const uint8_t raw_s1 = (d[5] >> 4) & 0x03U;
    const uint8_t raw_s2 = (d[5] >> 6) & 0x03U;
    const uint8_t s1 = RC_NormalizeSwitch(raw_s1);
    const uint8_t s2 = RC_NormalizeSwitch(raw_s2);
    const int16_t wheel = (int16_t)((d[16] | (d[17] << 8)) - RC_CH_VALUE_OFFSET);

    /* 数据异常（通道超范围、拨杆值非法）直接丢弃，防止失控 */
    const int16_t lim = RC_CH_VALUE_MAX - RC_CH_VALUE_OFFSET;
    if (ch0 > lim || ch0 < -lim || ch1 > lim || ch1 < -lim ||
        ch2 > lim || ch2 < -lim || ch3 > lim || ch3 < -lim ||
        wheel > lim || wheel < -lim || s1 == 0U || s2 == 0U)
    {
        return false;
    }

    out->rc.ch0 = ch0;
    out->rc.ch1 = ch1;
    out->rc.ch2 = ch2;
    out->rc.ch3 = ch3;
    out->rc.wheel = wheel;
    /* 实测：DR16 原始 s1 是右拨、s2 是左拨；项目逻辑 s1=左拨、s2=右拨，这里交换。 */
    out->rc.s1 = s2;
    out->rc.s2 = s1;
    out->mouse.x = (int16_t)(d[6] | (d[7] << 8));
    out->mouse.y = (int16_t)(d[8] | (d[9] << 8));
    out->mouse.z = (int16_t)(d[10] | (d[11] << 8));
    out->mouse.press_l = d[12];
    out->mouse.press_r = d[13];
    out->key = (uint16_t)(d[14] | (d[15] << 8));
    return true;
}

void Remote_Init(void)
{
    memset(&rc_ctrl, 0, sizeof(rc_ctrl));
    rc_last_frame_tick = 0U;
    rc_arm_ready = 0U;
    RemoteStartRx();
}

/*
 * 双上保护：s1 与 s2 同时在上档时，立即撤销解锁并禁止任何输出。
 * 触发后必须把 s2 拨回下档重新 armed 才可能再有动作，因此"双上"本身
 * 永远不可能构成发射状态。
 * 放在解码之后、发布之前调用，保护与拨杆状态同帧生效，
 * 不会留给任务 10 ms 的旧 armed 窗口。
 */
static void RC_ApplyProtect(RC_Ctrl_t *c)
{
    if (c->rc.s1 == RC_SW_UP && c->rc.s2 == RC_SW_UP)
    {
        c->protect = 1U;
        c->armed = 0U;
    }
    else
    {
        c->protect = 0U;
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance != UART5)
    {
        return;
    }

    if (Size == RC_FRAME_SIZE)
    {
        SCB_InvalidateDCache_by_Addr((uint32_t *)rc_dma_buf, RC_DMA_BUF_SIZE);
        RC_Ctrl_t tmp = rc_ctrl;
        if (RemoteDecode(rc_dma_buf, &tmp))
        {
            tmp.online = 1U;
            RC_ApplyProtect(&tmp);
            rc_ctrl = tmp;
            rc_last_frame_tick = HAL_GetTick();
        }
    }

    RemoteStartRx();
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != UART5)
    {
        return;
    }
    (void)HAL_UART_Abort(huart);
    RemoteStartRx();
}

void Remote_Update(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    /* 双上保护优先于解锁：双上时 armed 恒为 0，任务侧全部 Release。
     * 右拨中档(ROUGH)或下档(FINE)都允许一次解锁；上档仍是 LOCKED。 */
    RC_ApplyProtect(&rc_ctrl);
    if (rc_ctrl.online != 0U &&
        (uint32_t)(HAL_GetTick() - rc_last_frame_tick) >= RC_OFFLINE_TIMEOUT_MS)
    {
        /* 掉线：清零所有输入，拨杆置中，避免保持最后一帧 */
        memset(&rc_ctrl, 0, sizeof(rc_ctrl));
        rc_ctrl.rc.s1 = RC_SW_MID;
        rc_ctrl.rc.s2 = RC_SW_MID;
        rc_arm_ready = 0U;
    }
    const bool neutral = rc_ctrl.rc.ch0 > -10 && rc_ctrl.rc.ch0 < 10 &&
                         rc_ctrl.rc.ch1 > -10 && rc_ctrl.rc.ch1 < 10 &&
                         rc_ctrl.rc.ch2 > -10 && rc_ctrl.rc.ch2 < 10 &&
                         rc_ctrl.rc.ch3 > -10 && rc_ctrl.rc.ch3 < 10;
    if (rc_ctrl.online != 0U && rc_ctrl.rc.s1 == RC_SW_UP &&
        rc_ctrl.rc.s2 == RC_SW_UP && neutral)
        rc_arm_ready = 1U;
    if (rc_ctrl.online != 0U && rc_ctrl.protect == 0U && rc_arm_ready &&
        rc_ctrl.rc.s1 == RC_SW_UP && neutral &&
        (rc_ctrl.rc.s2 == RC_SW_MID || rc_ctrl.rc.s2 == RC_SW_DOWN))
    {
        rc_ctrl.armed = 1U;
        rc_arm_ready = 0U;
    }
    __set_PRIMASK(primask);
}

void Remote_Get(RC_Ctrl_t *out)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *out = rc_ctrl;
    __set_PRIMASK(primask);
}

bool Remote_IsOnline(void)
{
    return rc_ctrl.online != 0U;
}