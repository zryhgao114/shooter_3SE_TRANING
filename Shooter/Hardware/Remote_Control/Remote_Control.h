#ifndef _REMOTE_CONTROL_H_
#define _REMOTE_CONTROL_H_

#include <stdint.h>
#include <stdbool.h>

/* DR16 / DT7 遥控器，UART5 (PD2) 100000bps 8E2，每 7ms 一帧 18 字节 */
#define RC_FRAME_SIZE        18U
#define RC_OFFLINE_TIMEOUT_MS 100U

#define RC_CH_VALUE_MIN      364
#define RC_CH_VALUE_MAX      1684
#define RC_CH_VALUE_OFFSET   1024

/* 逻辑拨杆值：1 上，2 中，3 下。
 * RemoteDecode 已把 DR16 原始值（1 上 / 3 中 / 2 下）归一化为 1/2/3。
 * 右拨 = s2：上1 LOCKED / 中2 ROUGH / 下3 FINE（中/下档均可 armed）
 * 左拨 = s1：上1 STOP / 中2 READY / 下3 PUSH */
#define RC_SW_UP             1U
#define RC_SW_MID            2U
#define RC_SW_DOWN           3U

/* 键盘位 */
#define RC_KEY_W      (1U << 0)
#define RC_KEY_S      (1U << 1)
#define RC_KEY_A      (1U << 2)
#define RC_KEY_D      (1U << 3)
#define RC_KEY_SHIFT  (1U << 4)
#define RC_KEY_CTRL   (1U << 5)
#define RC_KEY_Q      (1U << 6)
#define RC_KEY_E      (1U << 7)
#define RC_KEY_R      (1U << 8)
#define RC_KEY_F      (1U << 9)
#define RC_KEY_G      (1U << 10)
#define RC_KEY_Z      (1U << 11)
#define RC_KEY_X      (1U << 12)
#define RC_KEY_C      (1U << 13)
#define RC_KEY_V      (1U << 14)
#define RC_KEY_B      (1U << 15)

typedef struct
{
    struct
    {
        int16_t ch0;      /* 右摇杆横向，-660~660 */
        int16_t ch1;      /* 右摇杆纵向 */
        int16_t ch2;      /* 左摇杆横向 */
        int16_t ch3;      /* 左摇杆纵向 */
        int16_t wheel;    /* 左上角拨轮 */
        uint8_t s1;       /* 左拨杆 */
        uint8_t s2;       /* 右拨杆 */
    } rc;

    struct
    {
        int16_t x;
        int16_t y;
        int16_t z;
        uint8_t press_l;
        uint8_t press_r;
    } mouse;

    uint16_t key;
    uint8_t  online;      /* 1：最近 RC_OFFLINE_TIMEOUT_MS 内收到有效帧 */
    uint8_t  armed;       /* 回中双上后，左拨保持 STOP、右拨切中/下解锁；掉线清 0 */
    uint8_t  protect;     /* 1：双上保护已触发（s1、s2 同时在上档）；此时 armed 恒为 0 */
    
} RC_Ctrl_t;

extern RC_Ctrl_t rc_ctrl;

void Remote_Init(void);                       /* 启动 UART5 DMA+IDLE 接收 */
void Remote_Update(void);                     /* 周期调用，处理掉线 */
void Remote_Get(RC_Ctrl_t *out);              /* 取一份一致的快照 */
bool Remote_IsOnline(void);
void RemoteTask(void *argument);              /* FreeRTOS 任务，10ms 周期 */

#endif
