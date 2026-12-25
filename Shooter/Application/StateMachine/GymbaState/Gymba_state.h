#ifndef _GYMBA_STATE_H_
#define _GYMBA_STATE_H_

#include <stdint.h>

/*
 * 云台状态机（yaw + pitch）
 *
 * 模块分工：
 *   Gymba_Init()     上电初始化（清状态、发 DM/MG 使能）
 *   Gymba_Rough()    快档：把 state.gymba_*_angle_step 写进云台结构体 g_gymba_state
 *   Gymba_Fine()     慢档：同上，写 FINE 档角度步长
 *   Gymba_Release()  释放：置 inactive，两轴零力矩
 *   Gymba_Run()      整体运行：1ms 调用一次，内部做 yaw 状态机 + pitch 限位
 *
 * yaw 内部状态：
 *   RELEASED  未接管/掉线/上锁，零力矩
 *   POSITION  正常定位，目标角不设绝对上限，可 360° 连续旋转
 *   STALL     堵转锁存，零力矩；摇杆回中或反向推解除
 */
typedef enum
{
    YAW_ST_RELEASED = 0,
    YAW_ST_POSITION = 1,
    YAW_ST_STALL    = 2,
} yaw_state_t;

/* 云台运行状态，调试器可观察 */
typedef struct
{
    uint8_t  active;              /* 1：已接管，电机出力中 */
    uint8_t  mode;                /* 0=FINE 1=ROUGH */
    uint8_t  pitch_trip;          /* 保留字段：pitch 已取消绝对限位，固定为 0 */
    uint8_t  pitch_fb_lost;       /* 1：pitch 反馈超时 */
    uint8_t  yaw_fb_lost;         /* 1：yaw 反馈超时 */
    uint8_t  yaw_stall;           /* 1：yaw 堵转锁存 */
    uint8_t  yaw_state;           /* yaw_state_t：0=RELEASED 1=POSITION 2=STALL */
    uint8_t  yaw_state_pad;       /* 对齐填充 */

    // 原速度映射字段（保留注释，已改用角度步长映射）：
    // float    yaw_rate_rad_s;      /* 当前档位写入的 yaw 目标角速度 */
    // float    pitch_rate_rad_s;    /* 当前档位写入的 pitch 目标角速度 */
    float    yaw_angle_step_rad;    /* 当前档位写入的 yaw 每 1ms 角度步长，rad */
    float    pitch_angle_step_rad;  /* 当前档位写入的 pitch 每 1ms 角度步长，rad */

    uint32_t pitch_trip_count;    /* pitch 越界触发次数（上升沿计数） */
    uint32_t yaw_stall_count;     /* yaw 堵转触发次数 */

    float    pitch_target_d;      /* pitch 目标角（度，±180） */
    float    pitch_real_d;        /* pitch 实测角（度） */
    float    pitch_limit_min_d;   /* 保留字段，未使用 */
    float    pitch_limit_max_d;   /* 保留字段，未使用 */

    float    yaw_target_rad;      /* yaw 目标角（raw，电机编码器系） */
    float    yaw_real_rad;        /* yaw 实测角（raw） */
    float    yaw_err_rad;         /* 位置误差（wrap 到 ±π 后，rad） */
} GymbaState_t;

extern GymbaState_t g_gymba_state;

void Gymba_Init(void);
void Gymba_Rough(void);
void Gymba_Fine(void);
void Gymba_Release(void);
void Gymba_Run(void);

#endif
