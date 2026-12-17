#ifndef DATA_COLLECT_H
#define DATA_COLLECT_H

#include <stdbool.h>
#include <stdint.h>

/*
 * 开环激励任务（直接发 CAN 帧，不经过电机控制模块/控制任务）。
 *
 * 用途：台架做系统辨识时，旁路正常的 PID 控制，直接向电机发力矩/电流指令。
 * 注意：本模块只直接激励内环对象：
 *   - Yaw / Dial : 力矩指令 (N*m) -> 电机响应（速度环对象）
 *   - Pitch      : iq 指令            -> 电机响应（速度环对象）
 *   - Shooter    : 电流指令 (C620)    -> 摩擦轮响应（速度环对象）
 * 不包含位置环；外环位置对象请在保留速度环的情况下另行测试。
 *
 * 默认假定：
 *   - CAN 已由 CANInit() 初始化；
 *   - 正常控制任务已经创建（用于接管时挂起）；
 *   - 调用 DataCollect_Init() 的时机在所有正常任务创建之后。
 * 如果移植到没有这些任务的工程，请把 DATA_COLLECT_TAKE_OVER_CONTROL 设为 0，
 * 并自行保证没有其他代码发送同一电机的 CAN 控制帧。
 */

#ifndef DATA_COLLECT_TASK_STACK
#define DATA_COLLECT_TASK_STACK 512U
#endif
#ifndef DATA_COLLECT_TASK_PRIORITY
#define DATA_COLLECT_TASK_PRIORITY 6U
#endif
#ifndef DATA_COLLECT_PERIOD_MS
#define DATA_COLLECT_PERIOD_MS 1U
#endif
#ifndef DATA_COLLECT_TAKE_OVER_CONTROL
#define DATA_COLLECT_TAKE_OVER_CONTROL 1
#endif
#ifndef DATA_COLLECT_STOP_NEUTRAL_MS
#define DATA_COLLECT_STOP_NEUTRAL_MS 5U
#endif

#ifndef DATACOLLECTBENCH_TASK_SIZE
#define DATACOLLECTBENCH_TASK_SIZE 512U
#endif
#ifndef DATACOLLECTBENCH_TASK_PRIORITY
#define DATACOLLECTBENCH_TASK_PRIORITY 4U
#endif

typedef enum
{
    DATA_COLLECT_MOTOR_NONE = 0,
    DATA_COLLECT_MOTOR_YAW,       /* DM6006，力矩 N*m，协议限幅 ±20，CAN3，ID 0x007 */
    DATA_COLLECT_MOTOR_PITCH,     /* MG6012-i8，iq，协议限幅 ±900，CAN1，ID 0x141 */
    DATA_COLLECT_MOTOR_DIAL,      /* DM4310，力矩 N*m，协议限幅 ±10，CAN3，ID 0x108 */
    DATA_COLLECT_MOTOR_SHOOTER1,  /* DJI3508 1号，C620 电流指令 ±16000，CAN2，ID 0x200 */
    DATA_COLLECT_MOTOR_SHOOTER2,
    DATA_COLLECT_MOTOR_SHOOTER3
} DataCollect_Motor_t;

typedef enum
{
    DATA_COLLECT_WAVE_STEP = 0,   /* 预延时 offset，激励段恒为 offset + amplitude */
    DATA_COLLECT_WAVE_SINE,       /* offset + amplitude * sin(2*pi*f*t) */
    DATA_COLLECT_WAVE_PRBS        /* offset ± amplitude，按 prbs_bit_ms 变一次 */
} DataCollect_Wave_t;

typedef enum
{
    DATA_COLLECT_STATE_IDLE = 0,
    DATA_COLLECT_STATE_PRE_DELAY,
    DATA_COLLECT_STATE_RUNNING,
    DATA_COLLECT_STATE_DONE,
    DATA_COLLECT_STATE_STOPPED,
    DATA_COLLECT_STATE_ERROR
} DataCollect_State_t;

typedef struct
{
    DataCollect_Motor_t motor;
    DataCollect_Wave_t  wave;

    /* 目标电机的指令单位：
     *   YAW/Dial : N*m
     *   PITCH    : iq
     *   Shooter  : C620 电流指令
     */
    float offset;
    float amplitude;

    /* 仅 SINE 使用；任务周期 1ms，频率应小于 500Hz。 */
    float frequency_hz;

    /* 预延时：目标电机保持 offset，其他电机保持 0。 */
    uint32_t pre_ms;

    /* 激励持续时间（不含 pre_ms）。 */
    uint32_t duration_ms;

    /* 仅 PRBS 使用：每个比特持续时间，必须大于 0。 */
    uint32_t prbs_bit_ms;

    /* PRBS 初始种子，传 0 使用默认非零种子。 */
    uint32_t prbs_seed;

} DataCollect_Config_t;

/* 创建内部任务；建议在 TaskInit 中，所有正常控制任务创建之后调用一次。 */
bool DataCollect_Init(void);

/* 开始一次开环测试。会复制 config，调用后 config 可释放。
 * 返回 false 表示参数非法、任务未创建或上一次测试尚未结束。
 * 应在任务上下文调用，不要在中断中调用。 */
bool DataCollect_Start(const DataCollect_Config_t *config);

/* 请求停止当前测试；任务会在下一个 1ms 周期发零指令并恢复控制任务。
 * 可在任务上下文任意时刻调用。 */
void DataCollect_Stop(void);

bool DataCollect_IsRunning(void);
DataCollect_State_t DataCollect_GetState(void);

/* 任务入口。通常由 DataCollect_Init 创建，不需要手动再创建。 */
void DataCollect_Task(void *argument);

//实际调用使用这个
static void DataCollectBenchTask(void *argument);
/* 可选：把这些全局变量加入 RM Studio Watch，便于在 PC 端同步记录实际输入。
 * g_data_collect_input 的单位随当前 target motor 变化（见 Config 注释）。 */
extern volatile float g_data_collect_input;
extern volatile uint32_t g_data_collect_elapsed_ms;
extern volatile uint32_t g_data_collect_tx_errors;

#endif /* DATA_COLLECT_H */
