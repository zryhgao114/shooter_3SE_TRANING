#include "Data_Collect.h"

#include "FreeRTOS.h"
#include "task.h"
#include "can.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/*
 * 直接发 CAN 帧的开环激励任务。
 *
 * 依赖：
 *   - CANInit() 已经初始化 CAN_Instance[0..2] 和 FDCAN1/2/3
 *   - 默认接管正常控制：挂起 GymbaTask / ShootTask / CANTransmit，并清空 CAN 发送队列
 *   - 不依赖 DM6006 / MG6012 / DM4310 / DJI3508 控制函数和 motor_t
 */

#if DATA_COLLECT_TAKE_OVER_CONTROL
extern TaskHandle_t GymbaTaskHandle;
extern TaskHandle_t ShootTaskHandle;
extern TaskHandle_t CANTransmitHandle;
#endif

/* 当前工程的 CAN 拓扑（来自 system.h / 各电机头文件）：
 *   CAN_Instance[0] -> FDCAN1 : MG6012-i8（Pitch）
 *   CAN_Instance[1] -> FDCAN2 : DJI3508 x3（Shooter）
 *   CAN_Instance[2] -> FDCAN3 : DM6006（Yaw） + DM4310（Dial）
 */
#define DC_CAN_INDEX_PITCH       0U
#define DC_CAN_INDEX_SHOOTER     1U
#define DC_CAN_INDEX_YAW         2U
#define DC_CAN_INDEX_DIAL        2U

#define DC_CAN_ID_YAW            0x007U
#define DC_CAN_ID_DIAL           0x108U
#define DC_CAN_ID_PITCH          0x141U
#define DC_CAN_ID_SHOOTER        0x200U

/* 协议限幅（和驱动层一致；真正测试建议先从小幅值开始）。 */
#define DC_YAW_T_MIN             (-20.0f)
#define DC_YAW_T_MAX             (20.0f)
#define DC_YAW_V_MIN             (-45.0f)
#define DC_YAW_V_MAX             (45.0f)
#define DC_YAW_P_MIN             (-12.5f)
#define DC_YAW_P_MAX             (12.5f)

#define DC_DIAL_T_MIN            (-10.0f)
#define DC_DIAL_T_MAX            (10.0f)
#define DC_DIAL_V_MIN            (-30.0f)
#define DC_DIAL_V_MAX            (30.0f)
#define DC_DIAL_P_MIN            (-12.5f)
#define DC_DIAL_P_MAX            (12.5f)

#define DC_PITCH_IQ_MIN          (-900.0f)
#define DC_PITCH_IQ_MAX          (900.0f)

#define DC_SHOOTER_CURRENT_MIN   (-16000.0f)
#define DC_SHOOTER_CURRENT_MAX   (16000.0f)

#define DC_TWO_PI                6.28318530717958647692f
#define DC_PRBS_DEFAULT_SEED     0x12345678U

/* MG6012 指令字 */
#define DC_LK_CMD_RUN            0x88U
#define DC_LK_CMD_CLEAR_ERROR    0x9BU
#define DC_LK_CMD_TORQUE         0xA1U

/* ---------------- 对 RM Studio Watch 可选的观测变量 ---------------- */
volatile float g_data_collect_input = 0.0f;
volatile uint32_t g_data_collect_elapsed_ms = 0U;
volatile uint32_t g_data_collect_tx_errors = 0U;

/* ---------------- 内部状态 ---------------- */
static TaskHandle_t s_task_handle = NULL;
static TaskHandle_t DataCollectHandle = NULL;
static DataCollect_Config_t s_config;
static volatile DataCollect_State_t s_state = DATA_COLLECT_STATE_IDLE;
static volatile uint8_t s_start_request = 0U;
static volatile uint8_t s_stop_request = 0U;

typedef struct
{
    float lo;
    float hi;
    uint8_t can_index;
} DcMotorRange_t;

static bool DcIsInRange(float value, float lo, float hi)
{
    return (value >= lo) && (value <= hi);
}

static bool DcMotorRange(DataCollect_Motor_t motor, DcMotorRange_t *range)
{
    if (range == NULL)
    {
        return false;
    }

    switch (motor)
    {
        case DATA_COLLECT_MOTOR_YAW:
            *range = (DcMotorRange_t){DC_YAW_T_MIN, DC_YAW_T_MAX, DC_CAN_INDEX_YAW};
            return true;
        case DATA_COLLECT_MOTOR_PITCH:
            *range = (DcMotorRange_t){DC_PITCH_IQ_MIN, DC_PITCH_IQ_MAX, DC_CAN_INDEX_PITCH};
            return true;
        case DATA_COLLECT_MOTOR_DIAL:
            *range = (DcMotorRange_t){DC_DIAL_T_MIN, DC_DIAL_T_MAX, DC_CAN_INDEX_DIAL};
            return true;
        case DATA_COLLECT_MOTOR_SHOOTER1:
        case DATA_COLLECT_MOTOR_SHOOTER2:
        case DATA_COLLECT_MOTOR_SHOOTER3:
            *range = (DcMotorRange_t){DC_SHOOTER_CURRENT_MIN,
                                      DC_SHOOTER_CURRENT_MAX,
                                      DC_CAN_INDEX_SHOOTER};
            return true;
        default:
            return false;
    }
}

static bool DcValidateConfig(const DataCollect_Config_t *config,
                             DcMotorRange_t *range)
{
    if (config == NULL || range == NULL)
    {
        return false;
    }
    if (!DcMotorRange(config->motor, range))
    {
        return false;
    }
    if (config->wave != DATA_COLLECT_WAVE_STEP &&
        config->wave != DATA_COLLECT_WAVE_SINE &&
        config->wave != DATA_COLLECT_WAVE_PRBS)
    {
        return false;
    }
    if (config->duration_ms == 0U)
    {
        return false;
    }
    if (config->duration_ms > (0xFFFFFFFFU - config->pre_ms))
    {
        return false;
    }
    if (!DcIsInRange(config->offset, range->lo, range->hi))
    {
        return false;
    }

    if (config->wave == DATA_COLLECT_WAVE_STEP)
    {
        const float end_value = config->offset + config->amplitude;
        if (!DcIsInRange(end_value, range->lo, range->hi))
        {
            return false;
        }
    }
    else
    {
        const float magnitude = fabsf(config->amplitude);
        const float low = config->offset - magnitude;
        const float high = config->offset + magnitude;
        if (!(low >= range->lo && high <= range->hi))
        {
            return false;
        }
    }

    if (config->wave == DATA_COLLECT_WAVE_SINE)
    {
        if (!(config->frequency_hz > 0.0f && config->frequency_hz < 500.0f))
        {
            return false;
        }
    }
    if (config->wave == DATA_COLLECT_WAVE_PRBS)
    {
        if (config->prbs_bit_ms == 0U)
        {
            return false;
        }
    }

    return true;
}

/* ---------------- CAN 发送 ---------------- */

static void DcSendRaw(uint8_t can_index, uint32_t id, const uint8_t *data)
{
    if (can_index >= CAN_COUNT || data == NULL ||
        CAN_Instance[can_index].can == NULL)
    {
        ++g_data_collect_tx_errors;
        return;
    }
    if (!Send_Data(CAN_Instance[can_index].can, id, data, 8U, 0U))
    {
        ++g_data_collect_tx_errors;
    }
}

static uint16_t DcFloatToUint(float value, float min_value, float max_value,
                              uint8_t bits)
{
    if (!(value >= min_value))
    {
        value = min_value;
    }
    else if (!(value <= max_value))
    {
        value = max_value;
    }

    const float span = max_value - min_value;
    const float max_int = (float)((1U << bits) - 1U);
    return (uint16_t)(((value - min_value) * max_int) / span);
}

static float DcClamp(float value, float min_value, float max_value)
{
    if (!(value >= min_value))
    {
        return min_value;
    }
    if (!(value <= max_value))
    {
        return max_value;
    }
    return value;
}

/* DM MIT 帧：kp=kd=0，只用力矩，位置/速度目标填 0 映射值。 */
static void DcSendDmCommand(uint8_t can_index, uint32_t id, float torque,
                            float p_min, float p_max,
                            float v_min, float v_max,
                            float t_min, float t_max)
{
    uint8_t data[8];
    const uint16_t pos_tmp = DcFloatToUint(0.0f, p_min, p_max, 16U);
    const uint16_t vel_tmp = DcFloatToUint(0.0f, v_min, v_max, 12U);
    const uint16_t tor_tmp = DcFloatToUint(torque, t_min, t_max, 12U);

    memset(data, 0, sizeof(data));
    data[0] = (uint8_t)(pos_tmp >> 8);
    data[1] = (uint8_t)(pos_tmp & 0xFFU);
    data[2] = (uint8_t)(vel_tmp >> 4);
    data[3] = (uint8_t)((vel_tmp & 0x0FU) << 4); /* kp=0 */
    data[4] = 0U;
    data[5] = 0U;                                /* kd=0 */
    data[6] = (uint8_t)((tor_tmp >> 8) & 0x0FU);
    data[7] = (uint8_t)(tor_tmp & 0xFFU);

    DcSendRaw(can_index, id, data);
}

static void DcSendYaw(float torque)
{
    DcSendDmCommand(DC_CAN_INDEX_YAW, DC_CAN_ID_YAW, torque,
                    DC_YAW_P_MIN, DC_YAW_P_MAX,
                    DC_YAW_V_MIN, DC_YAW_V_MAX,
                    DC_YAW_T_MIN, DC_YAW_T_MAX);
}

static void DcSendDial(float torque)
{
    DcSendDmCommand(DC_CAN_INDEX_DIAL, DC_CAN_ID_DIAL, torque,
                    DC_DIAL_P_MIN, DC_DIAL_P_MAX,
                    DC_DIAL_V_MIN, DC_DIAL_V_MAX,
                    DC_DIAL_T_MIN, DC_DIAL_T_MAX);
}

static void DcSendPitch(float iq)
{
    iq = DcClamp(iq, DC_PITCH_IQ_MIN, DC_PITCH_IQ_MAX);
    const int16_t iq_raw = (int16_t)iq;
    const uint16_t iq_u = (uint16_t)iq_raw;
    uint8_t data[8];

    memset(data, 0, sizeof(data));
    data[0] = (uint8_t)DC_LK_CMD_TORQUE;
    data[4] = (uint8_t)(iq_u & 0xFFU);
    data[5] = (uint8_t)((iq_u >> 8) & 0xFFU);

    DcSendRaw(DC_CAN_INDEX_PITCH, DC_CAN_ID_PITCH, data);
}

/* target_slot 为 0/1/2 时给对应摩擦轮发 current_cmd，其余两路为 0。
 * 等于 0xFF 时三路全部发 0。 */
static void DcSendShooter(float current_cmd, uint8_t target_slot)
{
    int16_t currents[3] = {0, 0, 0};

    if (target_slot < 3U)
    {
        current_cmd = DcClamp(current_cmd, DC_SHOOTER_CURRENT_MIN,
                              DC_SHOOTER_CURRENT_MAX);
        currents[target_slot] = (int16_t)current_cmd;
    }

    uint8_t data[8];
    for (uint32_t i = 0U; i < 3U; ++i)
    {
        const uint16_t raw = (uint16_t)currents[i];
        data[i * 2U] = (uint8_t)((raw >> 8) & 0xFFU);
        data[i * 2U + 1U] = (uint8_t)(raw & 0xFFU);
    }
    data[6] = 0U;
    data[7] = 0U;

    DcSendRaw(DC_CAN_INDEX_SHOOTER, DC_CAN_ID_SHOOTER, data);
}

static void DcSendDmEnable(uint8_t can_index, uint32_t id)
{
    uint8_t data[8];
    for (uint32_t i = 0U; i < 7U; ++i)
    {
        data[i] = 0xFFU;
    }
    data[7] = 0xFCU;
    DcSendRaw(can_index, id, data);
}

static void DcSendPitchEnable(void)
{
    uint8_t data[8];
    memset(data, 0, sizeof(data));
    data[0] = (uint8_t)DC_LK_CMD_CLEAR_ERROR;
    DcSendRaw(DC_CAN_INDEX_PITCH, DC_CAN_ID_PITCH, data);

    memset(data, 0, sizeof(data));
    data[0] = (uint8_t)DC_LK_CMD_RUN;
    DcSendRaw(DC_CAN_INDEX_PITCH, DC_CAN_ID_PITCH, data);
}

static void DcEnableTarget(DataCollect_Motor_t motor)
{
    switch (motor)
    {
        case DATA_COLLECT_MOTOR_YAW:
            DcSendDmEnable(DC_CAN_INDEX_YAW, DC_CAN_ID_YAW);
            break;
        case DATA_COLLECT_MOTOR_PITCH:
            DcSendPitchEnable();
            break;
        case DATA_COLLECT_MOTOR_DIAL:
            DcSendDmEnable(DC_CAN_INDEX_DIAL, DC_CAN_ID_DIAL);
            break;
        case DATA_COLLECT_MOTOR_SHOOTER1:
        case DATA_COLLECT_MOTOR_SHOOTER2:
        case DATA_COLLECT_MOTOR_SHOOTER3:
            /* C620 收到电流帧即可工作，无需单独使能帧。 */
            break;
        default:
            break;
    }
}

/* 每毫秒发目标电机指令，其余电机保持零指令。 */
static void DcSendAll(const DataCollect_Config_t *config, float target_command)
{
    float yaw = 0.0f;
    float pitch = 0.0f;
    float dial = 0.0f;
    float shooter = 0.0f;
    uint8_t shooter_slot = 0xFFU;

    switch (config->motor)
    {
        case DATA_COLLECT_MOTOR_YAW:
            yaw = target_command;
            break;
        case DATA_COLLECT_MOTOR_PITCH:
            pitch = target_command;
            break;
        case DATA_COLLECT_MOTOR_DIAL:
            dial = target_command;
            break;
        case DATA_COLLECT_MOTOR_SHOOTER1:
            shooter = target_command;
            shooter_slot = 0U;
            break;
        case DATA_COLLECT_MOTOR_SHOOTER2:
            shooter = target_command;
            shooter_slot = 1U;
            break;
        case DATA_COLLECT_MOTOR_SHOOTER3:
            shooter = target_command;
            shooter_slot = 2U;
            break;
        default:
            break;
    }

    DcSendYaw(yaw);
    DcSendDial(dial);
    DcSendPitch(pitch);
    DcSendShooter(shooter, shooter_slot);

    g_data_collect_input = target_command;
}

/* ---------------- 正常控制任务接管 ---------------- */

static void DcTakeOverControl(void)
{
#if DATA_COLLECT_TAKE_OVER_CONTROL
    if (CANTransmitHandle != NULL)
    {
        vTaskSuspend(CANTransmitHandle);
    }
    if (GymbaTaskHandle != NULL)
    {
        vTaskSuspend(GymbaTaskHandle);
    }
    if (ShootTaskHandle != NULL)
    {
        vTaskSuspend(ShootTaskHandle);
    }

    /* 清掉控制任务已经排进发送队列的旧帧，避免恢复时突然补发。 */
    for (uint32_t i = 0U; i < CAN_COUNT; ++i)
    {
        if (CAN_Instance[i].tx_queue != NULL)
        {
            CAN_TxFrame_t stale;
            while (xQueueReceive(CAN_Instance[i].tx_queue, &stale, 0U) == pdPASS)
            {
            }
        }
    }
#endif
}

static void DcReleaseControl(void)
{
#if DATA_COLLECT_TAKE_OVER_CONTROL
    if (GymbaTaskHandle != NULL)
    {
        vTaskResume(GymbaTaskHandle);
    }
    if (ShootTaskHandle != NULL)
    {
        vTaskResume(ShootTaskHandle);
    }
    if (CANTransmitHandle != NULL)
    {
        vTaskResume(CANTransmitHandle);
    }
#endif
}

/* ---------------- 激励波形 ---------------- */

static uint32_t DcXorshift32(uint32_t *state)
{
    uint32_t x = *state;
    if (x == 0U)
    {
        x = DC_PRBS_DEFAULT_SEED;
    }
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

__weak bool Send_Data(FDCAN_HandleTypeDef *can, uint32_t id, const uint8_t *data, uint8_t dlc, uint8_t is_extended)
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

/* ---------------- 对外 API ---------------- */

bool DataCollect_Init(void)
{
    taskENTER_CRITICAL();
    if (s_task_handle != NULL)
    {
        taskEXIT_CRITICAL();
        return true;
    }
    s_state = DATA_COLLECT_STATE_IDLE;
    s_start_request = 0U;
    s_stop_request = 0U;
    g_data_collect_input = 0.0f;
    g_data_collect_elapsed_ms = 0U;
    g_data_collect_tx_errors = 0U;
    taskEXIT_CRITICAL();

    TaskHandle_t handle = NULL;
    if (xTaskCreate(DataCollect_Task, "DataCollect",
                    DATA_COLLECT_TASK_STACK, NULL,
                    DATA_COLLECT_TASK_PRIORITY, &handle) != pdPASS)
    {
        return false;
    }

    taskENTER_CRITICAL();
    s_task_handle = handle;
    taskEXIT_CRITICAL();
    return true;
}

bool DataCollect_Start(const DataCollect_Config_t *config)
{
    DcMotorRange_t range;
    if (!DcValidateConfig(config, &range))
    {
        return false;
    }
    if (CAN_Instance[range.can_index].can == NULL)
    {
        return false;
    }

    taskENTER_CRITICAL();
    if (s_task_handle == NULL ||
        s_state == DATA_COLLECT_STATE_PRE_DELAY ||
        s_state == DATA_COLLECT_STATE_RUNNING)
    {
        taskEXIT_CRITICAL();
        return false;
    }
    s_config = *config;
    s_stop_request = 0U;
    s_start_request = 1U;
    s_state = DATA_COLLECT_STATE_PRE_DELAY;
    g_data_collect_input = 0.0f;
    g_data_collect_elapsed_ms = 0U;
    g_data_collect_tx_errors = 0U;
    taskEXIT_CRITICAL();

    (void)xTaskNotifyGive(s_task_handle);
    return true;
}

void DataCollect_Stop(void)
{
    taskENTER_CRITICAL();
    s_stop_request = 1U;
    taskEXIT_CRITICAL();
}

bool DataCollect_IsRunning(void)
{
    return (s_state == DATA_COLLECT_STATE_PRE_DELAY) ||
           (s_state == DATA_COLLECT_STATE_RUNNING);
}

DataCollect_State_t DataCollect_GetState(void)
{
    return s_state;
}

static void DataCollectBenchTask(void *argument)
{
    (void)argument;

    /* 给正常任务/CAN 留出启动时间，实际台架可调大 */
    vTaskDelay(pdMS_TO_TICKS(2000));

    const DataCollect_Config_t cfg = {
        .motor = DATA_COLLECT_MOTOR_PITCH,   /* MG6012，iq 指令 */
        .wave = DATA_COLLECT_WAVE_STEP,
        .offset = 0.0f,
        .amplitude = 50.0f,                  /* 先从小幅值开始 */
        .frequency_hz = 0.0f,                /* STEP 不用 */
        .pre_ms = 1000U,                     /* 先保持 1 秒零指令 */
        .duration_ms = 2000U,                /* 阶跃保持 2 秒 */
        .prbs_bit_ms = 20U,                  /* PRBS 才用 */
        .prbs_seed = 1U
    };

    if (DataCollect_Start(&cfg))
    {
        while (DataCollect_IsRunning())
        {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }

    vTaskDelete(NULL);
}

void DataCollect_Task(void *argument)
{
    (void)argument;

    for (;;)
    {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        DataCollect_Config_t config;
        bool should_run = false;

        taskENTER_CRITICAL();
        if (s_start_request != 0U)
        {
            config = s_config;
            s_start_request = 0U;
            if (s_stop_request != 0U)
            {
                s_stop_request = 0U;
                s_state = DATA_COLLECT_STATE_STOPPED;
            }
            else
            {
                should_run = true;
                s_state = DATA_COLLECT_STATE_PRE_DELAY;
            }
        }
        taskEXIT_CRITICAL();

        if (!should_run)
        {
            continue;
        }

        DcMotorRange_t range;
        if (!DcMotorRange(config.motor, &range) ||
            CAN_Instance[range.can_index].can == NULL)
        {
            taskENTER_CRITICAL();
            s_state = DATA_COLLECT_STATE_ERROR;
            taskEXIT_CRITICAL();
            continue;
        }

        DcTakeOverControl();
        DcEnableTarget(config.motor);

        TickType_t period_ticks = pdMS_TO_TICKS(DATA_COLLECT_PERIOD_MS);
        if (period_ticks == 0U)
        {
            period_ticks = 1U;
        }

        const TickType_t start_tick = xTaskGetTickCount();
        const uint64_t total_ms =
            (uint64_t)config.pre_ms + (uint64_t)config.duration_ms;

        uint32_t prbs_state = (config.prbs_seed != 0U)
                                  ? config.prbs_seed
                                  : DC_PRBS_DEFAULT_SEED;
        uint32_t prbs_last_bit = 0xFFFFFFFFU;
        uint32_t prbs_word = 0U;
        uint8_t stop_seen = 0U;

        for (;;)
        {
            if (s_stop_request != 0U)
            {
                stop_seen = 1U;
                break;
            }

            const TickType_t now_tick = xTaskGetTickCount();
            const uint32_t elapsed_ms =
                (uint32_t)((now_tick - start_tick) *
                           (TickType_t)portTICK_PERIOD_MS);
            if ((uint64_t)elapsed_ms >= total_ms)
            {
                break;
            }

            float command = config.offset;
            if (elapsed_ms < config.pre_ms)
            {
                s_state = DATA_COLLECT_STATE_PRE_DELAY;
                command = config.offset;
            }
            else
            {
                s_state = DATA_COLLECT_STATE_RUNNING;
                const uint32_t excite_ms = elapsed_ms - config.pre_ms;

                if (config.wave == DATA_COLLECT_WAVE_STEP)
                {
                    command = config.offset + config.amplitude;
                }
                else if (config.wave == DATA_COLLECT_WAVE_SINE)
                {
                    const float t = (float)excite_ms * 0.001f;
                    command = config.offset +
                              config.amplitude *
                                  sinf(DC_TWO_PI * config.frequency_hz * t);
                }
                else
                {
                    const uint32_t bit_index =
                        excite_ms / config.prbs_bit_ms;
                    if (bit_index != prbs_last_bit)
                    {
                        prbs_word = DcXorshift32(&prbs_state);
                        prbs_last_bit = bit_index;
                    }
                    command = config.offset +
                              (((prbs_word & 1U) != 0U)
                                   ? config.amplitude
                                   : -config.amplitude);
                }
            }

            g_data_collect_elapsed_ms = elapsed_ms;
            DcSendAll(&config, command);
            vTaskDelay(period_ticks);
        }

        /* 结束时先保持零指令若干周期，再恢复控制任务。 */
        g_data_collect_input = 0.0f;
        for (uint32_t i = 0U; i < DATA_COLLECT_STOP_NEUTRAL_MS; ++i)
        {
            DcSendAll(&config, 0.0f);
            vTaskDelay(period_ticks);
        }

        DcReleaseControl();

        taskENTER_CRITICAL();
        s_stop_request = 0U;
        s_state = (stop_seen != 0U) ? DATA_COLLECT_STATE_STOPPED
                                    : DATA_COLLECT_STATE_DONE;
        taskEXIT_CRITICAL();
    }
}
