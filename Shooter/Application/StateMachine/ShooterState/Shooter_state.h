#ifndef _SHOOTER_STATE_H_
#define _SHOOTER_STATE_H_

#include <stdint.h>

/*
 * 发射机构状态机（摩擦轮 + 拨盘）
 *
 * 模块分工：
 *   Shoot_Init()   上电初始化（清状态、发 DM4310 使能）
 *   Shoot_Ready()  READY：把 state.shoot_speed 写进发射结构体，摩擦轮慢速待机，拨盘释放
 *   Shoot_Push()   PUSH ：写入 PUSH 速度，摩擦轮按斜坡加速到稳定
 *   Shoot_Load()   LOAD ：摩擦轮释放，拨盘以固定低速连续向上推 SHOOT_LOAD_PUSH_TIME_MS
 *   Shoot_Block()  STOP/BLOCK：释放摩擦轮和拨盘
 *   Shoot_Run()    整体运行：1ms 调用一次，摩擦轮斜坡 + PUSH 内拨盘一格一格拨弹 + 发帧
 *
 * 速度单位：state.shoot_speed 按“电机转子 rpm”解释；模块内部换算成
 * 输出轴 rad/s 后写进 DJI3508.targetrotationrate。
 */
typedef struct
{
    uint8_t  active;         /* 1：READY/PUSH 接管中 */
    uint8_t  mode;           /* 0=STOP/BLOCK 1=READY 2=PUSH 3=LOAD */
    uint8_t  fric_enabled;   /* 1：摩擦轮允许出力 */
    uint8_t  firing;         /* 1：本周期拨了一格 */
    uint8_t  blocked;        /* 1：PUSH 但摩擦轮未到速，拒绝拨弹 */
    uint8_t  fric_fb_lost;   /* 1：任一摩擦轮反馈超时 */
    uint8_t  dial_fb_lost;   /* 1：拨盘反馈超时 */
    uint8_t  dir_fault_mask; /* 转向自检故障位：bit0=左 bit1=右 bit2=上 */
    uint8_t  load_running;   /* 1：LOAD 正在按固定低速推动 */
    uint8_t  load_done;      /* 1：LOAD 本次推动时间已到，拨盘保持最终目标 */

    float    ready_rpm;      /* READY 档摩擦轮目标（转子 rpm） */
    float    push_rpm;       /* PUSH  档摩擦轮目标（转子 rpm） */
    float    target_rad_s;   /* 当前档位目标（输出轴 rad/s） */
    float    fric_cmd_rad_s; /* 斜坡后的实际指令（输出轴 rad/s） */
    uint32_t stir_steps;     /* 累计拨弹格数 */
} ShooterState_t;

extern ShooterState_t g_shooter_state;

void Shoot_Init(void);
void Shoot_Ready(void);
void Shoot_Push(void);
void Shoot_Load(void);
void Shoot_Block(void);
void Shoot_Run(void);

#endif
