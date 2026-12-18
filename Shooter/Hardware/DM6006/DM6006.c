#include "DM6006.h"
#include <string.h>
#include <stdint.h>
#include <math.h>
#include "PID.h"
#include "motor_init.h"
#include "FreeRTOS.h"
#include "system.h"
#include "motor_safety.h"

motor_t DM6006;

//外部PID：位置环 -> 速度环 -> 力矩
static pid_type pid_6006_pos;
static pid_type pid_6006_speed;

static uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits)
{
    if (x < x_min) x = x_min;
    else if (x > x_max) x = x_max;

    float span = x_max - x_min;
    return (uint16_t)((x - x_min) * ((float)((1U << bits) - 1U)) / span);
}

static float uint_to_float(uint16_t x_int, float x_min, float x_max, uint8_t bits)
{
    float span = x_max - x_min;
    return ((float)x_int) * span / ((float)((1U << bits) - 1U)) + x_min;
}

//把角度误差折算到 -PI~PI，避免多圈后误差跳变
static float wrap_pi(float angle)
{
    angle = fmodf(angle + DM6006_PI, DM6006_TWO_PI);
    if (angle < 0.0f) angle += DM6006_TWO_PI;
    return angle - DM6006_PI;
}

void DM6006_MotorInit(motor_t *mot)
{
    if (mot == NULL) return;

    memset(mot, 0, sizeof(motor_t));

    mot->type = MOTOR_DM6006;
    mot->id = GIMBAL_YAW_MOTOR_ID;
    mot->CAN_id = GIMBAL_YAW_MOTOR_ID;
    mot->dir = (GIMBAL_YAW_DIRECTION > 0) ? FORWARD : REVERSE;
    mot->Reductionratio = 1;

    mot->positionPID = &pid_6006_pos;
    mot->speedPID = &pid_6006_speed;

    PID_Init(mot->positionPID,
             GIMBAL_YAW_POS_KP, GIMBAL_YAW_POS_KI, GIMBAL_YAW_POS_KD,
             GIMBAL_YAW_POS_OUT_MAX, GIMBAL_YAW_POS_INT_MAX);

    PID_Init(mot->speedPID,
             GIMBAL_YAW_SPEED_KP, GIMBAL_YAW_SPEED_KI, GIMBAL_YAW_SPEED_KD,
             GIMBAL_YAW_SPEED_OUT_MAX, GIMBAL_YAW_SPEED_INT_MAX);

    mot->targetangle = 0.0f;
    mot->targetrotationrate = 0.0f;
    mot->out = 0;
}

/*
 * 达妙 MIT 反馈帧(8字节)：
 *   data[0]      : 高4位错误码 | 低4位电机ID
 *   data[1..2]   : 位置 (16bit, ±P_MAX)
 *   data[3..4]   : 速度 (12bit, ±V_MAX)
 *   data[4..5]   : 力矩 (12bit, ±T_MAX)
 *   data[6]      : MOS温度
 *   data[7]      : 转子温度
 */
void DM6006Motor_ParaHandle(motor_t *mot, uint8_t adata[])
{
    if (mot == NULL || adata == NULL) return;
    if ((adata[0] & 0x0FU) != (mot->id & 0x0FU)) return;

    mot->feedback.FrameCounter++;
    mot->error_id = (uint8_t)(adata[0] >> 4);
    mot->feedback.Temperature = adata[6] > adata[7] ? adata[6] : adata[7];

    uint16_t pos_raw = (uint16_t)(((uint16_t)adata[1] << 8) | adata[2]);
    uint16_t vel_raw = (uint16_t)(((uint16_t)adata[3] << 4) | ((uint16_t)adata[4] >> 4));
    uint16_t tor_raw = (uint16_t)(((uint16_t)(adata[4] & 0x0FU) << 8) | adata[5]);

    float pos = uint_to_float(pos_raw, DM6006_P_MIN, DM6006_P_MAX, 16);
    float vel = uint_to_float(vel_raw, DM6006_V_MIN, DM6006_V_MAX, 12);
    float tor = uint_to_float(tor_raw, DM6006_T_MIN, DM6006_T_MAX, 12);

    mot->realangle = pos * (float)mot->dir;
    mot->realrotationrate = vel * (float)mot->dir;
    mot->feedback.Current = (int16_t)(tor * 100.0f);
}

/*
 * 每1ms调用一次：
 *   positionPID: 目标角度 -> 目标转速
 *   speedPID   : 目标转速 -> 目标力矩
 * MIT帧里 kp/kd 填0，只用力矩，闭环全部在本工程的PID里做。
 */
void DM6006Control(void)
{
    motor_t *mot = &DM6006;

    if (mot->positionPID == NULL || mot->speedPID == NULL) return;

    //1. 位置误差折算到 -PI~PI
    float angle_error = wrap_pi(mot->targetangle - mot->realangle);
    float pos_target = mot->realangle + angle_error;

    //2. 位置环 -> 目标转速
    float target_speed = PID_Calculate(mot->positionPID, pos_target, mot->realangle);

    //3. 速度环 -> 目标力矩
    float target_torque = PID_Calculate(mot->speedPID, target_speed, mot->realrotationrate);

    if (target_torque > DM6006_T_MAX)  target_torque = DM6006_T_MAX;
    if (target_torque < DM6006_T_MIN)  target_torque = DM6006_T_MIN;
    if (target_speed > DM6006_V_MAX)   target_speed = DM6006_V_MAX;
    if (target_speed < DM6006_V_MIN)   target_speed = DM6006_V_MIN;

    mot->out = (int16_t)(target_torque * 100.0f);

    //4. 打包 MIT 帧
    uint16_t pos_tmp = float_to_uint(pos_target * (float)mot->dir, DM6006_P_MIN, DM6006_P_MAX, 16);
    uint16_t vel_tmp = float_to_uint(target_speed * (float)mot->dir, DM6006_V_MIN, DM6006_V_MAX, 12);
    uint16_t kp_tmp  = float_to_uint(0.0f, DM6006_KP_MIN, DM6006_KP_MAX, 12);
    uint16_t kd_tmp  = float_to_uint(0.0f, DM6006_KD_MIN, DM6006_KD_MAX, 12);
    uint16_t tor_tmp = float_to_uint(target_torque * (float)mot->dir, DM6006_T_MIN, DM6006_T_MAX, 12);

    mot->can_txframe.id = mot->CAN_id;
    mot->can_txframe.is_extended = 0;   //标准帧，与 0x017 反馈帧一致
    mot->can_txframe.dlc = 8U;

    mot->can_txframe.data[0] = (uint8_t)(pos_tmp >> 8);
    mot->can_txframe.data[1] = (uint8_t)(pos_tmp & 0xFFU);
    mot->can_txframe.data[2] = (uint8_t)(vel_tmp >> 4);
    mot->can_txframe.data[3] = (uint8_t)(((vel_tmp & 0x0FU) << 4) | ((kp_tmp >> 8) & 0x0FU));
    mot->can_txframe.data[4] = (uint8_t)(kp_tmp & 0xFFU);
    mot->can_txframe.data[5] = (uint8_t)(kd_tmp >> 4);
    mot->can_txframe.data[6] = (uint8_t)(((kd_tmp & 0x0FU) << 4) | ((tor_tmp >> 8) & 0x0FU));
    mot->can_txframe.data[7] = (uint8_t)(tor_tmp & 0xFFU);
}

//使能帧: 7个0xFF + 0xFC
void DM6006Enable(QueueHandle_t can_tx_queue)
{
    if (can_tx_queue == NULL) return;

    CAN_TxFrame_t frame;
    memset(&frame, 0, sizeof(frame));

    frame.id = DM6006.CAN_id;
    frame.is_extended = 0;              //标准帧
    frame.dlc = 8U;

    for (uint8_t i = 0; i < 7U; i++) frame.data[i] = 0xFFU;
    frame.data[7] = 0xFCU;

    (void)xQueueSend(can_tx_queue, &frame, 0U);
}

/*
 * 释放：发送 kp=kd=0、力矩=0 的 MIT 帧，电机保持使能但不出力，
 * 同时把目标对齐到当前位置并清掉PID，下次接管时不会有跳变。
 */
void DM6006Release(void)
{
    motor_t *mot = &DM6006;

    if (mot->positionPID != NULL) PID_Reset(mot->positionPID);
    if (mot->speedPID != NULL)    PID_Reset(mot->speedPID);
    mot->targetangle = mot->realangle;
    mot->targetrotationrate = 0.0f;
    mot->out = 0;

    uint16_t pos_tmp = float_to_uint(0.0f, DM6006_P_MIN, DM6006_P_MAX, 16);
    uint16_t vel_tmp = float_to_uint(0.0f, DM6006_V_MIN, DM6006_V_MAX, 12);
    uint16_t tor_tmp = float_to_uint(0.0f, DM6006_T_MIN, DM6006_T_MAX, 12);

    mot->can_txframe.id = mot->CAN_id;
    mot->can_txframe.is_extended = 0;
    mot->can_txframe.dlc = 8U;

    mot->can_txframe.data[0] = (uint8_t)(pos_tmp >> 8);
    mot->can_txframe.data[1] = (uint8_t)(pos_tmp & 0xFFU);
    mot->can_txframe.data[2] = (uint8_t)(vel_tmp >> 4);
    mot->can_txframe.data[3] = (uint8_t)((vel_tmp & 0x0FU) << 4);   //kp=0
    mot->can_txframe.data[4] = 0x00U;
    mot->can_txframe.data[5] = 0x00U;                               //kd=0
    mot->can_txframe.data[6] = (uint8_t)((tor_tmp >> 8) & 0x0FU);
    mot->can_txframe.data[7] = (uint8_t)(tor_tmp & 0xFFU);
}

void DM6006Send(QueueHandle_t can_tx_queue)
{
    if (can_tx_queue == NULL) return;

    (void)xQueueSend(can_tx_queue, &DM6006.can_txframe, 0U);
}

/*
 * 云台 yaw 轴安全保护：疯转(飞车) + 堵转
 *   疯转：实际转速超过"位置环最大指令转速的 1.5 倍"（以电机最高转速为上限），
 *         并持续 DM6006_OVER_CNT 个周期。
 *   堵转：位置误差大、转速≈0、力矩指令饱和三者同时成立，并持续 DM6006_STALL_CNT 个周期。
 *         （只满足"转速≈0 + 力矩饱和"属于重力保持，不算堵转，必须同时有角度误差）
 *   两个故障任一成立即置 protect=1；故障消失并持续 DM6006_RECOVER_CNT 后自动解除。
 *   按 1ms 周期调用，计数单位即 ms。
 */
static uint16_t dm6006_over_cnt;        //疯转持续计数
static uint16_t dm6006_stall_cnt;       //堵转持续计数
static uint16_t dm6006_recover_cnt;     //恢复持续计数
static uint32_t dm6006_last_frame;      //上一帧反馈计数，用来判断反馈是否更新
static MotorSafetyTimer_t yaw_over_timer, yaw_stall_timer, yaw_recover_timer;

void DM6006_Judge(void)
{
    motor_t *mot = &DM6006;

    float speed;
    float torque_cmd;
    float angle_err;
    float over_speed;
    //没有新反馈(丢帧)时不判断，避免拿旧数据误判
    if (mot->feedback.FrameCounter == dm6006_last_frame) return;
    dm6006_last_frame = mot->feedback.FrameCounter;
    if (mot->error_id > 1U || mot->feedback.Temperature >= 70)
    {
        mot->protect = 1U;
        return;
    }
    speed = mot->realrotationrate;
    if (speed < 0.0f) speed = -speed;
    torque_cmd = mot->out;
    if (torque_cmd < 0.0f) torque_cmd = -torque_cmd;
    angle_err = wrap_pi(mot->targetangle - mot->realangle);
    if (angle_err < 0.0f) angle_err = -angle_err;
    /*
     * 疯转阈值：位置环最多只能把目标转速给到 GIMBAL_YAW_POS_OUT_MAX，
     * 实际转速超过它的 1.5 倍就是失控；再用电机最高转速兜底，避免阈值超过物理极限。
     * 没有外部PID时退回电机允许的最高转速。
     */
    over_speed = DM6006_V_MAX;
    if (mot->positionPID != NULL)
    {
        over_speed = GIMBAL_YAW_POS_OUT_MAX * DM6006_OVER_RATIO;
        if (over_speed > DM6006_V_MAX) over_speed = DM6006_V_MAX;
    }
    //1. 疯转：转速达到/超过疯转阈值
    if (speed >= over_speed)
    {
        dm6006_over_cnt = MotorSafetyDuration(&yaw_over_timer, 1U, GYMBA_FB_TIMEOUT_MS);
    }
    else
    {
        dm6006_over_cnt = 0U;
        (void)MotorSafetyDuration(&yaw_over_timer, 0U, GYMBA_FB_TIMEOUT_MS);
    }
    //2. 堵转：位置误差大 + 转速≈0 + 力矩指令饱和
    if ((speed <= DM6006_STALL_SPEED)
        && (angle_err >= DM6006_STALL_ANGLE)
        && (torque_cmd >= DM6006_STALL_TORQUE))
    {
        dm6006_stall_cnt = MotorSafetyDuration(&yaw_stall_timer, 1U, GYMBA_FB_TIMEOUT_MS);
    }
    else
    {
        dm6006_stall_cnt = 0U;
        (void)MotorSafetyDuration(&yaw_stall_timer, 0U, GYMBA_FB_TIMEOUT_MS);
    }
    if ((dm6006_over_cnt >= DM6006_OVER_CNT) || (dm6006_stall_cnt >= DM6006_STALL_CNT))
    {
        mot->protect = 1U;
        dm6006_recover_cnt = 0U;
        (void)MotorSafetyDuration(&yaw_recover_timer, 0U, GYMBA_FB_TIMEOUT_MS);
    }
    else if (mot->protect != 0U && now.online != 0U &&
             now.rc.s1 == RC_SW_UP && now.rc.s2 == RC_SW_UP)
    {
        //故障消失并持续一段时间才解除，滤掉抖动
        dm6006_recover_cnt = MotorSafetyDuration(&yaw_recover_timer, 1U, GYMBA_FB_TIMEOUT_MS);
        if (dm6006_recover_cnt >= DM6006_RECOVER_CNT)
        {
            mot->protect = 0U;
            dm6006_recover_cnt = 0U;
        }
    }
    else
    {
        dm6006_recover_cnt = 0U;
        (void)MotorSafetyDuration(&yaw_recover_timer, 0U, GYMBA_FB_TIMEOUT_MS);
    }
}