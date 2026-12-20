#include "DM4310.h"
#include <string.h>
#include <math.h>
#include "motor_init.h"
#include "PID.h"
#include "FreeRTOS.h"
#include "system.h"

motor_t DM4310;

//外部PID：位置环 -> 速度环 -> 力矩
static pid_type pid_dial_pos;
static pid_type pid_dial_speed;

static float uint_to_float(uint16_t x_int, float x_min, float x_max, uint8_t bits)
{
    float span = x_max - x_min;
    return ((float)x_int) * span / ((float)((1U << bits) - 1U)) + x_min;
}

/*
 * 拨盘电机位置映射范围是 [-PMAX, +PMAX]，PMAX = 106.814rad：
 * realangle 超过 +106.814 后会跳回 -106.814，所以目标角/角度误差也必须按
 * 整个量程回绕：x > +PMAX 时 x -= 2*PMAX；x < -PMAX 时 x += 2*PMAX。
 */
float DM4310WrapPosition(float angle)
{
    const float span = DIAL_P_MAX - DIAL_P_MIN;
    while (angle > DIAL_P_MAX) angle -= span;
    while (angle < DIAL_P_MIN) angle += span;
    return angle;
}

/* 位置速度模式控制帧：8 字节 = 小端 float P_des + 小端 float V_des */
static void DM4310PackPosVel(motor_t *mot, float p_des, float v_des)
{
    mot->can_txframe.id = mot->CAN_id;
    mot->can_txframe.is_extended = 0;   // 标准帧
    mot->can_txframe.dlc = 8U;
    memcpy(&mot->can_txframe.data[0], &p_des, sizeof(p_des));
    memcpy(&mot->can_txframe.data[4], &v_des, sizeof(v_des));
}

void DM4310_MotorInit(motor_t *mot)
{
    if (mot == NULL) return;

    memset(mot, 0, sizeof(motor_t));

    mot->type = MOTOR_DM4310;
    mot->id = DIAL_MOTOR_ID;
    mot->CAN_id = DIAL_MOTOR_ID;
    mot->dir = (DIAL_DIRECTION > 0) ? FORWARD : REVERSE;
    mot->Reductionratio = 1;

    mot->positionPID = &pid_dial_pos;
    mot->speedPID = &pid_dial_speed;

    PID_Init(mot->positionPID,
             DIAL_POS_KP, DIAL_POS_KI, DIAL_POS_KD,
             DIAL_POS_OUT_MAX, DIAL_POS_INT_MAX, DIAL_POS_FILTER_PARAM);

    PID_Init(mot->speedPID,
             DIAL_SPEED_KP, DIAL_SPEED_KI, DIAL_SPEED_KD,
             DIAL_SPEED_OUT_MAX, DIAL_SPEED_INT_MAX,  DIAL_SPEED_FILTER_PARAM);

    mot->targetangle = 0.0f;
    mot->targetrotationrate = 0.0f;
    mot->out = 0;
}

/*
 * 达妙 MIT 反馈帧(8字节)：
 *   data[0]      : 高4位错误码 | 低4位电机ID
 *   data[1..2]   : 位置 (16bit, ±P_MAX)
 *   data[3..4]   : 速度 (12bit, ±V_MAX)  data[3]=高8位, data[4]高4位=低4位
 *   data[4..5]   : 力矩 (12bit, ±T_MAX)  data[4]低4位=高4位, data[5]=低8位
 *   data[6]      : MOS温度
 *   data[7]      : 转子温度
 */
void DM4310Motor_ParaHandle(motor_t *mot, uint8_t adata[])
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

    float pos = uint_to_float(pos_raw, DIAL_P_MIN, DIAL_P_MAX, 16);
    float vel = uint_to_float(vel_raw, DIAL_V_MIN, DIAL_V_MAX, 12);
    float tor = uint_to_float(tor_raw, DIAL_T_MIN, DIAL_T_MAX, 12);

    mot->realangle = pos * (float)mot->dir;
    mot->realrotationrate = vel * (float)mot->dir;
    mot->feedback.Current = (int16_t)(tor * 100.0f);
}

/*
 * 每1ms调用一次：
 *   positionPID: 目标角度 -> 目标转速（位置速度模式的 V_des 速度限制）
 *   speedPID   : 仍计算力矩只用于 out 调试量（协议帧里没有力矩字段，也不再用它判堵转）
 * 位置速度模式帧 = float P_des + float V_des，电机内部位置环负责到位。
 */
void DM4310Control(void)
{
    motor_t *mot = &DM4310;
    if (mot->positionPID == NULL || mot->speedPID == NULL) return;

    //1. 位置误差按拨盘实际 PMAX 量程回绕（跨过 +106.814 -> -106.814 的跳变）
    float angle_error = DM4310WrapPosition(mot->targetangle - mot->realangle);
    float pos_target = DM4310WrapPosition(mot->realangle + angle_error);

    //2. 位置环 -> 目标转速
    float target_speed = PID_Calculate(mot->positionPID, pos_target, mot->realangle);

    //3. 速度环 -> 目标力矩
    float target_torque = PID_Calculate(mot->speedPID, target_speed, mot->realrotationrate);

    if (target_torque > DIAL_T_MAX)  target_torque = DIAL_T_MAX;
    if (target_torque < DIAL_T_MIN)  target_torque = DIAL_T_MIN;
    if (target_speed > DIAL_V_MAX)   target_speed = DIAL_V_MAX;
    if (target_speed < DIAL_V_MIN)   target_speed = DIAL_V_MIN;

    mot->out = (int16_t)(target_torque * 100.0f);

    //4. 位置速度模式帧：P_des 最近等价目标角，V_des 为速度限制
    float vel_limit = fabsf(target_speed);
    if (vel_limit < DIAL_POS_VEL_LIMIT_MIN) vel_limit = DIAL_POS_VEL_LIMIT_MIN;
    if (vel_limit > DIAL_POS_OUT_MAX) vel_limit = DIAL_POS_OUT_MAX;
    DM4310PackPosVel(mot, pos_target * (float)mot->dir, vel_limit);
}

//使能帧（位置速度模式帧地址 0x108）: 7个0xFF + 0xFC
void DM4310Enable(QueueHandle_t can_tx_queue)
{
    if (can_tx_queue == NULL) return;

    CAN_TxFrame_t frame;
    memset(&frame, 0, sizeof(frame));

    frame.id = DM4310.CAN_id;
    frame.is_extended = 0;              //标准帧
    frame.dlc = 8U;

    for (uint8_t i = 0; i < 7U; i++) frame.data[i] = 0xFFU;
    frame.data[7] = 0xFCU;   // 使能
    (void)xQueueSend(can_tx_queue, &frame, 0U);
}

void DM4310Release(void)
{
    motor_t *mot = &DM4310;

    if (mot->positionPID != NULL) PID_Reset(mot->positionPID);
    if (mot->speedPID != NULL)    PID_Reset(mot->speedPID);
    mot->targetangle = mot->realangle;
    mot->targetrotationrate = 0.0f;
    mot->out = 0;

    mot->can_txframe.id = mot->CAN_id;
    mot->can_txframe.is_extended = 0;
    mot->can_txframe.dlc = 8U;
    for (uint8_t i = 0U; i < 7U; i++) mot->can_txframe.data[i] = 0xFFU;
    mot->can_txframe.data[7] = 0xFDU;   // 失能帧：位置速度模式没有零力矩帧
}

void DM4310Send(QueueHandle_t can_tx_queue)
{
    if (can_tx_queue == NULL) return;

    (void)xQueueSend(can_tx_queue, &DM4310.can_txframe, 0U);
}

/*
 * 拨盘 DM4310 安全保护（位置速度模式）：只保留疯转(飞车)
 *   疯转：实际转速超过"位置环最大指令转速的 1.5 倍"（以电机最高转速为上限），
 *         并持续 DM4310_OVER_CNT 个周期。
 *   不再用外部“位置误差大 + 低速 + 虚拟力矩饱和”判堵转：位置速度模式的
 *   起步/换向阶段本来就低速，会被误判后反复进 PROTECT（表现为拨盘卡死、
 *   红绿交替闪、摩擦轮也只短暂给电）。堵转/过载由电机内部保护及故障码负责。
 */
static uint16_t dm4310_over_cnt;        //疯转持续计数
static uint16_t dm4310_recover_cnt;     //恢复持续计数
static uint32_t dm4310_last_frame;      //上一帧反馈计数，用来判断反馈是否更新

void DM4310_Judge(void)
{
    motor_t *mot = &DM4310;

    float speed;
    float over_speed;
    //没有新反馈(丢帧)时不判断，避免拿旧数据误判
    if (mot->feedback.FrameCounter == dm4310_last_frame) return;
    dm4310_last_frame = mot->feedback.FrameCounter;
    speed = mot->realrotationrate;
    if (speed < 0.0f) speed = -speed;
    /*
     * 疯转阈值：位置环最多只能把目标转速给到 DIAL_POS_OUT_MAX，
     * 实际转速超过它的 1.5 倍就是失控；再用电机最高转速兜底，避免阈值超过物理极限。
     * 没有外部PID时退回电机允许的最高转速。
     */
    over_speed = DIAL_V_MAX;
    if (mot->positionPID != NULL)
    {
        over_speed = DIAL_POS_OUT_MAX * DM4310_OVER_RATIO;
        if (over_speed > DIAL_V_MAX) over_speed = DIAL_V_MAX;
    }
    //1. 疯转：转速达到/超过疯转阈值
    if (speed >= over_speed)
    {
        if (dm4310_over_cnt < DM4310_OVER_CNT) dm4310_over_cnt++;
    }
    else
    {
        dm4310_over_cnt = 0U;
    }
    if (dm4310_over_cnt >= DM4310_OVER_CNT)
    {
        mot->protect = 1U;
        dm4310_recover_cnt = 0U;
    }
    else if (mot->protect != 0U)
    {
        //故障消失并持续一段时间才解除，滤掉抖动
        if (dm4310_recover_cnt < DM4310_RECOVER_CNT) dm4310_recover_cnt++;
        if (dm4310_recover_cnt >= DM4310_RECOVER_CNT)
        {
            mot->protect = 0U;
            dm4310_recover_cnt = 0U;
        }
    }
}
