#include "MG6012-i8.h"
#include <string.h>
#include "motor_init.h"
#include "PID.h"
#include "FreeRTOS.h"
#include "system.h"
#include "math.h"

motor_t MG6012_i8;

//外部PID：位置环 -> 速度环 -> 力矩电流
static pid_type pid_mg6012_pos;
static pid_type pid_mg6012_speed;

//机械零位对应的编码器值，运行时可调用 MG6012_i8SetZero() 重新标定
static uint16_t mg6012_zero_encoder = (uint16_t)GIMBAL_PITCH_ZERO_POINT;
static uint16_t mg6012_last_encoder = 0U;
static uint8_t  mg6012_encoder_valid = 0U;
static float    mg6012_speed_lpf = 0.0f;

void MGMotorInit(motor_t *motor)
{
    if (motor == NULL) return;

    memset(motor, 0, sizeof(motor_t));

    motor->type = MOTOR_MG6012;
    motor->id = GIMBAL_PITCH_MOTOR_ID;
    motor->CAN_id = GIMBAL_PITCH_TX_ID;
    motor->dir = (GIMBAL_PITCH_DIRECTION > 0) ? FORWARD : REVERSE;
    motor->Reductionratio = 1;      //角度/转速都按输出轴计算

    //绑定外部PID（位置环 + 速度环）
    motor->positionPID = &pid_mg6012_pos;
    motor->speedPID = &pid_mg6012_speed;

    PID_Init(motor->positionPID,
             GIMBAL_PITCH_POS_KP, GIMBAL_PITCH_POS_KI, GIMBAL_PITCH_POS_KD,
             GIMBAL_PITCH_POS_OUT_MAX, GIMBAL_PITCH_POS_INT_MAX, GIMBAL_PITCH_POS_FILTER_PARAM);   //out_max, int_max

    PID_Init(motor->speedPID,
             GIMBAL_PITCH_SPEED_KP, GIMBAL_PITCH_SPEED_KI, GIMBAL_PITCH_SPEED_KD,
             GIMBAL_PITCH_SPEED_OUT_MAX, GIMBAL_PITCH_SPEED_INT_MAX, GIMBAL_PITCH_SPEED_FILTER_PARAM);

    motor->targetangle = 0.0f;
    motor->targetrotationrate = 0.0f;
    motor->out = 0;

    mg6012_last_encoder = 0U;
    mg6012_encoder_valid = 0U;
    mg6012_speed_lpf = 0.0f;
}

/*
 * 瓴控 0x9C / 0xA1 / 0xA2 / 0xA3 / 0xA4 的反馈帧格式是同一套：
 *   data[0]      : 指令字
 *   data[1]      : 温度 (int8)
 *   data[2..3]   : iq 电流值 (int16, 小端)
 *   data[4..5]   : 转速 (int16, 1dps/LSB, 小端)
 *   data[6..7]   : 编码器 (uint16, 小端)
 * 注意：0xA4 的反馈里没有多圈角度，角度只能由编码器换算。
 */
void MG6012_i8Motor_ParaHandle(motor_t *mot, uint8_t adata[])
{
    if (mot == NULL || adata == NULL) return;

    uint8_t cmd = adata[0];
    if (cmd != LK_CMD_TORQUE && cmd != LK_CMD_MULTI_TURN && cmd != LK_CMD_READ_STATE)
    {
        return;
    }

    mot->feedback.FrameCounter++;
    mot->feedback.Temperature = (int16_t)(int8_t)adata[1];

    mot->feedback.Current = (int16_t)((uint16_t)adata[2] | ((uint16_t)adata[3] << 8));

    int16_t speed_dps = (int16_t)((uint16_t)adata[4] | ((uint16_t)adata[5] << 8));
    uint16_t encoder  = (uint16_t)((uint16_t)adata[6] | ((uint16_t)adata[7] << 8));

    mot->feedback.Encoder = encoder;
    mg6012_last_encoder = encoder;
    mg6012_encoder_valid = 1U;

    //编码器是单圈绝对值(0~65535)，相对机械零位换算成 -PI~PI
    int16_t encoder_delta = (int16_t)(encoder - mg6012_zero_encoder);
    mot->realangle = (float)encoder_delta * MG6012_ENC2RAD * (float)mot->dir;

    /* 0xA1 反馈 speed_dps 为电机转子转速，除以 8:1 减速比还原输出轴角速度，再做一阶低通滤除齿隙抖动 */
    float raw_rate = ((float)speed_dps / MG6012_GEAR_RATIO) * MG6012_DEG2RAD * (float)mot->dir;
    mg6012_speed_lpf += 0.30f * (raw_rate - mg6012_speed_lpf);
    mot->realrotationrate = mg6012_speed_lpf;
}

/* 先发 0x88 让驱动器从关闭状态进入运行，再发 0xA1 iq=0 进入转矩闭环。
 * V2.35：0x88 = 电机运行/使能，0xA1 = 转矩闭环；0x88 不是置零。 */
void MG6012_i8Enable(QueueHandle_t can_tx_queue)
{
    if (can_tx_queue == NULL) return;

    CAN_TxFrame_t frame;
    memset(&frame, 0, sizeof(frame));

    frame.id = MG6012_i8.CAN_id;
    frame.is_extended = 0;
    frame.dlc = 8U;

    /* 1. 电机运行命令 0x88 */
    frame.data[0] = LK_CMD_RUN;
    (void)xQueueSend(can_tx_queue, &frame, 0U);

    /* 2. 转矩闭环，iq=0，不发力 */
    frame.data[0] = LK_CMD_TORQUE;
    (void)xQueueSend(can_tx_queue, &frame, 0U);
}

/* 清除电机错误标志（0x9B）。LK 上电瞬间欠压/过流锁存后，只发 0x88 是使能不上的，
 * 必须先清错；错误未消失时驱动器不会清，重复发也安全。 */
void MG6012_i8ClearError(QueueHandle_t can_tx_queue)
{
    if (can_tx_queue == NULL) return;

    CAN_TxFrame_t frame;
    memset(&frame, 0, sizeof(frame));

    frame.id = MG6012_i8.CAN_id;
    frame.is_extended = 0;
    frame.dlc = 8U;
    frame.data[0] = LK_CMD_CLEAR_ERROR;

    (void)xQueueSend(can_tx_queue, &frame, 0U);
}

/*
 * 释放：发送 iq=0 的 0xA1 力矩帧，电机不出力。
 * 目标对齐到当前角度并清掉PID，下次接管时不会有跳变。
 */
void MG6012_i8Release(void)
{
    motor_t *mot = &MG6012_i8;

    if (mot->positionPID != NULL) PID_Reset(mot->positionPID);
    if (mot->speedPID != NULL)    PID_Reset(mot->speedPID);
    mg6012_speed_lpf = 0.0f;
    mot->targetangle = mot->realangle;
    mot->targetrotationrate = 0.0f;
    mot->out = 0;

    mot->can_txframe.id = mot->CAN_id;
    mot->can_txframe.is_extended = 0;
    mot->can_txframe.dlc = 8U;
    memset(mot->can_txframe.data, 0, sizeof(mot->can_txframe.data));
    mot->can_txframe.data[0] = (uint8_t)LK_CMD_TORQUE;
}

/*
 * 每1ms调用一次：
 *   positionPID: 目标角度 -> 目标转速
 *   speedPID   : 目标转速 -> 力矩电流 iq
 * 有外部PID时发 0xA1 力矩帧；没有外部PID时退回 0xA4 内部位置环。
 */

/* 把角度折算到 (-π, π] */
static float MG6012_WrapPi(float angle)
{
    angle = fmodf(angle + MG6012_PI, 2.0f * MG6012_PI);
    if (angle < 0.0f)
    {
        angle += 2.0f * MG6012_PI;
    }
    return angle - MG6012_PI;
}

void MG6012_i8Control(void)
{
    motor_t *mot = &MG6012_i8;

    mot->can_txframe.id = mot->CAN_id;
    mot->can_txframe.is_extended = 0;   //11位标准帧
    mot->can_txframe.dlc = 8U;

    if (mot->positionPID == NULL || mot->speedPID == NULL)
    {
        //没有外部PID：用电机自带的多圈位置环
        int32_t target_deg_x100 = (int32_t)((mot->targetangle * (float)mot->dir) * MG6012_RAD2DEG * 100.0f);
        uint32_t angle_u = (uint32_t)target_deg_x100;
        uint16_t max_speed = (uint16_t)MG6012_MAX_SPEED_DPS;

        mot->can_txframe.data[0] = (uint8_t)LK_CMD_MULTI_TURN;
        mot->can_txframe.data[1] = 0x00U;
        /* V2.35：DATA[2..3] = maxSpeed，DATA[4..7] = angleControl */
        mot->can_txframe.data[2] = (uint8_t)(max_speed & 0xFFU);
        mot->can_txframe.data[3] = (uint8_t)((max_speed >> 8) & 0xFFU);
        mot->can_txframe.data[4] = (uint8_t)(angle_u & 0xFFU);
        mot->can_txframe.data[5] = (uint8_t)((angle_u >> 8) & 0xFFU);
        mot->can_txframe.data[6] = (uint8_t)((angle_u >> 16) & 0xFFU);
        mot->can_txframe.data[7] = (uint8_t)((angle_u >> 24) & 0xFFU);
        mot->out = 0;
        return;
    }

    //1. 先把目标折算到当前角度附近，再算误差
    float angle_err  = MG6012_WrapPi(mot->targetangle - mot->realangle);
    float pos_target = mot->realangle + angle_err;

    //2. 位置环 -> 目标转速(rad/s)
    float target_speed = PID_Calculate(mot->positionPID, pos_target, mot->realangle);

    //3. 速度环 -> 力矩电流（原第 2 步）
    float target_iq = PID_Calculate(mot->speedPID, target_speed, mot->realrotationrate);

    //3. iq 限幅
    if (target_iq > GIMBAL_PITCH_SPEED_OUT_MAX)  target_iq = GIMBAL_PITCH_SPEED_OUT_MAX;
    if (target_iq < -GIMBAL_PITCH_SPEED_OUT_MAX) target_iq = -GIMBAL_PITCH_SPEED_OUT_MAX;

    int16_t iq = (int16_t)(target_iq * (float)mot->dir);
    uint16_t iq_u = (uint16_t)iq;
    mot->out = iq;

    //4. 打包 0xA1 转矩帧（V2.35：DATA[4..5] = iqControl）
    mot->can_txframe.data[0] = (uint8_t)LK_CMD_TORQUE;
    mot->can_txframe.data[1] = 0x00U;
    mot->can_txframe.data[2] = 0x00U;
    mot->can_txframe.data[3] = 0x00U;
    mot->can_txframe.data[4] = (uint8_t)(iq_u & 0xFFU);
    mot->can_txframe.data[5] = (uint8_t)((iq_u >> 8) & 0xFFU);
    mot->can_txframe.data[6] = 0x00U;
    mot->can_txframe.data[7] = 0x00U;
}

void MG6012_i8Send(QueueHandle_t can_tx_queue)
{
    if (can_tx_queue == NULL) return;

    (void)xQueueSend(can_tx_queue, &MG6012_i8.can_txframe, 0U);
}

//把当前机械位置标定为0rad（上电后云台摆到机械零位时调用一次）
void MG6012_i8SetZero(void)
{
    if (mg6012_encoder_valid == 0U) return;

    mg6012_zero_encoder = mg6012_last_encoder;
    MG6012_i8.realangle = 0.0f;

    if (MG6012_i8.positionPID != NULL)
    {
        MG6012_i8.positionPID->integral = 0.0f;
        MG6012_i8.positionPID->last_error = 0.0f;
    }
    if (MG6012_i8.speedPID != NULL)
    {
        MG6012_i8.speedPID->integral = 0.0f;
        MG6012_i8.speedPID->last_error = 0.0f;
    }
}

/*
 * 云台 pitch 轴 MG6012 安全保护：疯转(飞车) + 堵转
 *   疯转：实际转速超过"位置环最大指令转速的 1.5 倍"（以电机最高转速为上限），
 *         并持续 MG6012_OVER_CNT 个周期。
 *   堵转：位置误差大、转速≈0、电流指令饱和三者同时成立，并持续 MG6012_STALL_CNT 个周期。
 *   任一故障成立即置 protect=1；故障消失并持续 MG6012_RECOVER_CNT 后自动解除。
 *   按 1ms 周期调用，计数单位即 ms。
 *   注意：没有外部PID时走电机内部位置环，此时按电机最高转速判疯转，且 mot->out 恒为0，
 *         不做堵转判断。
 */
static uint16_t mg6012_over_cnt;        //疯转持续计数
static uint16_t mg6012_stall_cnt;       //堵转持续计数
static uint16_t mg6012_recover_cnt;     //恢复持续计数
static uint32_t mg6012_last_frame;      //上一帧反馈计数，用来判断反馈是否更新

void MG6012_Judge(void)
{
    motor_t *mot = &MG6012_i8;

    float speed;
    float current_cmd;
    float angle_err;
    float over_speed;
    //没有新反馈(丢帧)时不判断，避免拿旧数据误判
    if (mot->feedback.FrameCounter == mg6012_last_frame) return;
    mg6012_last_frame = mot->feedback.FrameCounter;
    speed = mot->realrotationrate;
    if (speed < 0.0f) speed = -speed;
    current_cmd = mot->out;
    if (current_cmd < 0.0f) current_cmd = -current_cmd;
    angle_err = MG6012_WrapPi(mot->targetangle - mot->realangle);
    if (angle_err > 3.14159265f)       angle_err -= 6.28318531f;
    else if (angle_err < -3.14159265f) angle_err += 6.28318531f;
    if (angle_err < 0.0f) angle_err = -angle_err;
    /*
     * 疯转阈值：位置环最多只能把目标转速给到 GIMBAL_PITCH_POS_OUT_MAX，
     * 实际转速超过它的 1.5 倍就是失控；再用电机最高转速兜底，避免阈值超过物理极限。
     * 没有外部PID（内部位置环）时按电机最高转速判断。
     */

      /* 外部位置环：POS_OUT_MAX 的 1.5 倍；内部 0xA4：0xA4 限速的 1.5 倍 */
    if (mot->positionPID != NULL)
    {
        over_speed = MG6012_OVER_SPEED_RAD;
    }
    else
    {
        over_speed = MG6012_OVER_SPEED_A4;
    }
    
    //1. 疯转：转速达到/超过疯转阈值
    if (speed >= over_speed)
    {
        if (mg6012_over_cnt < MG6012_OVER_CNT) mg6012_over_cnt++;
    }
    else
    {
        mg6012_over_cnt = 0U;
    }
    //2. 堵转：位置误差大 + 转速≈0 + 电流指令饱和（仅外部PID闭环时有效）
    if ((mot->positionPID != NULL) && (mot->speedPID != NULL)
        && (speed <= MG6012_STALL_SPEED)
        && (angle_err >= MG6012_STALL_ANGLE)
        && (current_cmd >= MG6012_STALL_CURRENT))
    {
        if (mg6012_stall_cnt < MG6012_STALL_CNT) mg6012_stall_cnt++;
    }
    else
    {
        mg6012_stall_cnt = 0U;
    }
    if ((mg6012_over_cnt >= MG6012_OVER_CNT) || (mg6012_stall_cnt >= MG6012_STALL_CNT))
    {
        mot->protect = 1U;
        mg6012_recover_cnt = 0U;
    }
    else if (mot->protect != 0U)
    {
        //故障消失并持续一段时间才解除，滤掉抖动
        if (mg6012_recover_cnt < MG6012_RECOVER_CNT) mg6012_recover_cnt++;
        if (mg6012_recover_cnt >= MG6012_RECOVER_CNT)
        {
            mot->protect = 0U;
            mg6012_recover_cnt = 0U;
        }
    }
}
