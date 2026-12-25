#include "DM4310_pitch.h"
#include <string.h>
#include <math.h>
#include "motor_init.h"
#include "PID.h"
#include "FreeRTOS.h"
#include "system.h"
#include "safety.h"

/*
 * 云台 pitch 驱动：DM4310，MIT 模式，FDCAN2。
 * 位置环 + 速度环 → 力矩，全部在本工程内部闭环，MIT 帧里 kp=kd=0，
 * 反馈是 MIT 位域格式。
 */

motor_t DM4310_Pitch;

//外部PID：位置环 -> 速度环 -> 力矩
static pid_type pid_pitch_pos;
static pid_type pid_pitch_speed;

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
    angle = fmodf(angle + PITCH_DM_PI, PITCH_DM_TWO_PI);
    if (angle < 0.0f) angle += PITCH_DM_TWO_PI;
    return angle - PITCH_DM_PI;
}

void DM4310_PitchInit(void)
{
    memset(&DM4310_Pitch, 0, sizeof(motor_t));

    DM4310_Pitch.type = MOTOR_DM4310;
    DM4310_Pitch.id = GIMBAL_PITCH_MOTOR_ID;
    DM4310_Pitch.CAN_id = GIMBAL_PITCH_MOTOR_ID;
    DM4310_Pitch.dir = (GIMBAL_PITCH_DIRECTION > 0) ? FORWARD : REVERSE;
    DM4310_Pitch.Reductionratio = 1;

    DM4310_Pitch.positionPID = &pid_pitch_pos;
    DM4310_Pitch.speedPID = &pid_pitch_speed;

    PID_Init(DM4310_Pitch.positionPID,
             GIMBAL_PITCH_POS_KP, GIMBAL_PITCH_POS_KI, GIMBAL_PITCH_POS_KD,
             GIMBAL_PITCH_POS_OUT_MAX, GIMBAL_PITCH_POS_INT_MAX,
             GIMBAL_PITCH_POS_FILTER_PARAM);

    PID_Init(DM4310_Pitch.speedPID,
             GIMBAL_PITCH_SPEED_KP, GIMBAL_PITCH_SPEED_KI, GIMBAL_PITCH_SPEED_KD,
             GIMBAL_PITCH_SPEED_OUT_MAX, GIMBAL_PITCH_SPEED_INT_MAX,
             GIMBAL_PITCH_SPEED_FILTER_PARAM);
    DM4310_Pitch.speedPID->integral_sep = GIMBAL_PITCH_SPEED_I_SEP;

    DM4310_Pitch.targetangle = 0.0f;
    DM4310_Pitch.targetrotationrate = 0.0f;
    DM4310_Pitch.out = 0;

}

/*
 * 达妙 MIT 反馈帧(8字节)，与拨盘 DM4310 相同：
 *   data[0]      : 高4位错误码 | 低4位电机ID
 *   data[1..2]   : 位置 (16bit, ±P_MAX)
 *   data[3..4]   : 速度 (12bit, ±V_MAX)
 *   data[4..5]   : 力矩 (12bit, ±T_MAX)
 *   data[6]      : MOS温度
 *   data[7]      : 转子温度
 * realangle 使用电机协议位置减固定零位、折算到 ±π 后乘方向（rad）；目标使用同一坐标系。
 */
void DM4310_PitchParaHandle(motor_t *mot, uint8_t adata[])
{
    if (mot == NULL || adata == NULL) return;

    if (mot->feedback.FrameCounter == 0U)
    {
        Motor_ResetRuntime(mot);
    }

    mot->feedback.FrameCounter++;
    mot->error_id = (uint8_t)(adata[0] >> 4);
    mot->feedback.Temperature = (int16_t)(int8_t)adata[7];

    uint16_t pos_raw = (uint16_t)(((uint16_t)adata[1] << 8) | adata[2]);
    uint16_t vel_raw = (uint16_t)(((uint16_t)adata[3] << 4) | ((uint16_t)adata[4] >> 4));
    uint16_t tor_raw = (uint16_t)(((uint16_t)(adata[4] & 0x0FU) << 8) | adata[5]);

    float pos = uint_to_float(pos_raw, PITCH_DM_P_MIN, PITCH_DM_P_MAX, 16);
    float vel = uint_to_float(vel_raw, PITCH_DM_V_MIN, PITCH_DM_V_MAX, 12);
    float tor = uint_to_float(tor_raw, PITCH_DM_T_MIN, PITCH_DM_T_MAX, 12);

    mot->realangle = wrap_pi(pos - GIMBAL_PITCH_ZERO_RAD) * (float)mot->dir;
    mot->realrotationrate = vel * (float)mot->dir;
    mot->feedback.Current = (int16_t)(tor * 100.0f);
}

/*
 * 每1ms调用一次：
 *   positionPID: 目标角度 -> 目标转速
 *   speedPID   : 目标转速 -> 目标力矩
 * MIT 帧里 kp/kd 填0，只用力矩，闭环全部在本工程的 PID 里做。
 */
void DM4310_PitchControl(void)
{
    motor_t *mot = &DM4310_Pitch;
    if (mot->positionPID == NULL || mot->speedPID == NULL) return;

    //1. 位置误差折算到 -PI~PI
    float angle_error = wrap_pi(mot->targetangle - mot->realangle);
    float pos_target = mot->realangle + angle_error;

    //2. 位置环 -> 目标转速
    float target_speed = PID_Calculate(mot->positionPID, pos_target, mot->realangle);

    //3. 速度环 -> 目标力矩（输出限幅即力矩限幅）
    float target_torque = PID_Calculate(mot->speedPID, target_speed, mot->realrotationrate);

    if (target_torque > GIMBAL_PITCH_SPEED_OUT_MAX)  target_torque = GIMBAL_PITCH_SPEED_OUT_MAX;
    if (target_torque < -GIMBAL_PITCH_SPEED_OUT_MAX) target_torque = -GIMBAL_PITCH_SPEED_OUT_MAX;
    if (target_torque > PITCH_DM_T_MAX) target_torque = PITCH_DM_T_MAX;
    if (target_torque < PITCH_DM_T_MIN) target_torque = PITCH_DM_T_MIN;
    if (target_speed > PITCH_DM_V_MAX)  target_speed = PITCH_DM_V_MAX;
    if (target_speed < PITCH_DM_V_MIN)  target_speed = PITCH_DM_V_MIN;

    mot->out = (int16_t)(target_torque * 100.0f);

    //4. 打包 MIT 帧
    uint16_t pos_tmp = float_to_uint(pos_target * (float)mot->dir + GIMBAL_PITCH_ZERO_RAD,
                                     PITCH_DM_P_MIN, PITCH_DM_P_MAX, 16);
    uint16_t vel_tmp = float_to_uint(target_speed * (float)mot->dir, PITCH_DM_V_MIN, PITCH_DM_V_MAX, 12);
    uint16_t kp_tmp  = float_to_uint(0.0f, PITCH_DM_KP_MIN, PITCH_DM_KP_MAX, 12);
    uint16_t kd_tmp  = float_to_uint(0.0f, PITCH_DM_KD_MIN, PITCH_DM_KD_MAX, 12);
    uint16_t tor_tmp = float_to_uint(target_torque * (float)mot->dir, PITCH_DM_T_MIN, PITCH_DM_T_MAX, 12);

    mot->can_txframe.id = mot->CAN_id;
    mot->can_txframe.is_extended = 0;   // 标准帧，与 0x16 反馈帧一致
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

//使能帧（MIT 帧 ID = 配置的 CAN ID 0x06）: 7个0xFF + 0xFC
void DM4310_PitchEnable(QueueHandle_t can_tx_queue)
{
    if (can_tx_queue == NULL) return;

    CAN_TxFrame_t frame;
    memset(&frame, 0, sizeof(frame));

    frame.is_extended = 0;              //标准帧
    frame.dlc = 8U;

    for (uint8_t i = 0; i < 7U; i++) frame.data[i] = 0xFFU;
    frame.id = DM4310_Pitch.CAN_id;
    frame.data[7] = 0xFCU;   // 使能
    (void)xQueueSend(can_tx_queue, &frame, 0U);
}

/*
 * 释放：发送 kp=kd=0、力矩=0 的 MIT 帧（电机保持使能但不出力），
 * 同时把目标对齐到当前位置并清掉 PID，下次接管时不会有跳变。
 */
void DM4310_PitchRelease(void)
{
    motor_t *mot = &DM4310_Pitch;

    if (mot->positionPID != NULL) PID_Reset(mot->positionPID);
    if (mot->speedPID != NULL)    PID_Reset(mot->speedPID);
    mot->targetangle = mot->realangle;
    mot->targetrotationrate = 0.0f;
    mot->out = 0;

    uint16_t pos_tmp = float_to_uint(0.0f, PITCH_DM_P_MIN, PITCH_DM_P_MAX, 16);
    uint16_t vel_tmp = float_to_uint(0.0f, PITCH_DM_V_MIN, PITCH_DM_V_MAX, 12);
    uint16_t tor_tmp = float_to_uint(0.0f, PITCH_DM_T_MIN, PITCH_DM_T_MAX, 12);

    mot->can_txframe.id = mot->CAN_id;
    mot->can_txframe.is_extended = 0;
    mot->can_txframe.dlc = 8U;

    mot->can_txframe.data[0] = (uint8_t)(pos_tmp >> 8);
    mot->can_txframe.data[1] = (uint8_t)(pos_tmp & 0xFFU);
    mot->can_txframe.data[2] = (uint8_t)(vel_tmp >> 4);
    mot->can_txframe.data[3] = (uint8_t)((vel_tmp & 0x0FU) << 4);   // kp=0
    mot->can_txframe.data[4] = 0x00U;
    mot->can_txframe.data[5] = 0x00U;                               // kd=0
    mot->can_txframe.data[6] = (uint8_t)((tor_tmp >> 8) & 0x0FU);
    mot->can_txframe.data[7] = (uint8_t)(tor_tmp & 0xFFU);
}

void DM4310_PitchSend(QueueHandle_t can_tx_queue)
{
    if (can_tx_queue == NULL) return;

    Safety_ReportCanQueueTx(GIMBAL_PITCH_CAN_INDEX,
                            xQueueSend(can_tx_queue, &DM4310_Pitch.can_txframe, 0U) == pdPASS);
}

/*
 * 云台 pitch 轴 DM4310 安全保护：疯转(飞车) + 堵转
 *   疯转：实际转速超过"位置环最大指令转速的 1.5 倍"（以电机最高转速为上限），
 *         并持续 PITCH_DM_OVER_CNT 个周期。
 *   堵转：位置误差大、转速≈0、力矩指令饱和三者同时成立，并持续 PITCH_DM_STALL_CNT 个周期。
 *   任一故障成立即置 protect=1 并锁存到 Safety（全车域），不再自动解除。
 *   堵转必须同时有 >=17° 的位置误差；目标领先量上限高于该阈值，
 *   因此受阻时仍可触发保护，正常小误差重力保持不会被当成堵转。
 *   带重力负载慢速上抬时误差/低速/力矩饱和也会同时成立，所以计时期间
 *   角度只要前进超过 PITCH_DM_STALL_PROGRESS_RAD 就重新计时，只有真正不动才锁存。
 *   按 1ms 周期调用，计数单位即 ms。
 */
static uint16_t pitch_over_cnt;        //疯转持续计数
static uint16_t pitch_stall_cnt;       //堵转持续计数
static float    pitch_stall_anchor;    //开始累计堵转时的实测角
static uint32_t pitch_last_frame;      //上一帧反馈计数，用来判断反馈是否更新

bool DM4310_PitchOverspeedPending(void)
{
    return pitch_over_cnt != 0U;
}

bool DM4310_PitchStallPending(void)
{
    return pitch_stall_cnt != 0U;
}

void DM4310_PitchJudge(void)
{
    motor_t *mot = &DM4310_Pitch;

    float speed;
    float torque_cmd;
    float angle_err;
    float over_speed;
    //没有新反馈(丢帧)时不判断，避免拿旧数据误判
    if (mot->feedback.FrameCounter == pitch_last_frame) return;
    pitch_last_frame = mot->feedback.FrameCounter;
    speed = mot->realrotationrate;
    if (speed < 0.0f) speed = -speed;
    torque_cmd = mot->out;
    if (torque_cmd < 0.0f) torque_cmd = -torque_cmd;
    angle_err = wrap_pi(mot->targetangle - mot->realangle);
    if (angle_err < 0.0f) angle_err = -angle_err;
    /*
     * 疯转阈值：位置环最多只能把目标转速给到 GIMBAL_PITCH_POS_OUT_MAX，
     * 实际转速超过它的 1.5 倍就是失控；再用电机最高转速兜底，避免阈值超过物理极限。
     */
    over_speed = PITCH_DM_V_MAX;
    if (mot->positionPID != NULL)
    {
        over_speed = GIMBAL_PITCH_POS_OUT_MAX * PITCH_DM_OVER_RATIO;
        if (over_speed > PITCH_DM_V_MAX) over_speed = PITCH_DM_V_MAX;
    }
    //1. 疯转：转速达到/超过疯转阈值
    if (speed >= over_speed)
    {
        if (pitch_over_cnt < PITCH_DM_OVER_CNT) pitch_over_cnt++;
    }
    else
    {
        pitch_over_cnt = 0U;
    }
    //2. 堵转：位置误差大 + 转速≈0 + 力矩指令饱和
    if ((speed <= PITCH_DM_STALL_SPEED)
        && (angle_err >= PITCH_DM_STALL_ANGLE)
        && (torque_cmd >= PITCH_DM_STALL_TORQUE))
    {
        if (pitch_stall_cnt == 0U ||
            fabsf(wrap_pi(mot->realangle - pitch_stall_anchor)) > PITCH_DM_STALL_PROGRESS_RAD)
        {
            pitch_stall_anchor = mot->realangle;
            pitch_stall_cnt = 0U;
        }
        if (pitch_stall_cnt < PITCH_DM_STALL_CNT) pitch_stall_cnt++;
    }
    else
    {
        pitch_stall_cnt = 0U;
    }
    if (pitch_over_cnt >= PITCH_DM_OVER_CNT)
    {
        mot->protect = 1U;
        Safety_Latch(SAFETY_DETAIL_PITCH_OVERSPEED);
    }
    if (pitch_stall_cnt >= PITCH_DM_STALL_CNT)
    {
        mot->protect = 1U;
        Safety_Latch(SAFETY_DETAIL_PITCH_STALL);
    }
}
