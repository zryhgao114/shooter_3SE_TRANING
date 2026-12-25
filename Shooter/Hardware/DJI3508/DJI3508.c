#include "DJI3508.h"
#include <string.h>
#include "motor_init.h"
#include "can.h"
#include "PID.h"
#include "FreeRTOS.h"
#include "system.h"
#include "safety.h"

//实例化3个摩擦轮电机
motor_t DJI3508[3];

//静态分配3个电机的速度环PID
static pid_type pid_3508_speed[3];

//统一初始化3个DJI3508摩擦轮电机 (绑定CAN1, 共用0x200)
void DJIMotorInit(void)
{
    static const motor_direction k_dir[3] = {
        SHOOTER_FRIC_DIR_1, SHOOTER_FRIC_DIR_2, SHOOTER_FRIC_DIR_3
    };

    for (int i = 0; i < 3; i++)
    {
        memset(&DJI3508[i], 0, sizeof(motor_t));

        DJI3508[i].type = MOTOR_3508;
        DJI3508[i].id = (uint32_t)(i + 1);              //电机ID: 1/2/3
        DJI3508[i].CAN_id = SHOOTER_FRIC_TX_ID;         //3个电机共用0x200
        DJI3508[i].dir = k_dir[i];                      //三轮均 FORWARD（反馈保持原始符号）
        DJI3508[i].Reductionratio = DJI3508_REDUCTIONRATIO;

        //绑定并初始化速度环PID
        DJI3508[i].speedPID = &pid_3508_speed[i];
        PID_Init(DJI3508[i].speedPID,
                 SHOOTER_FRIC_SPEED_KP, SHOOTER_FRIC_SPEED_KI, SHOOTER_FRIC_SPEED_KD,
                 SHOOTER_FRIC_SPEED_OUT_MAX, SHOOTER_FRIC_SPEED_INT_MAX, SHOOTER_FILTER_PARAM);

        DJI3508[i].positionPID = NULL;                  //摩擦轮不需要位置环

        DJI3508[i].realcirnum = 0;
        DJI3508[i].initangle = 0.0f;
        DJI3508[i].realangle = 0.0f;
        DJI3508[i].targetrotationrate = 0.0f;
    }
}

/*
 * CAN1 接收回调里调用
 * 反馈帧: 机械角度[0..1] | 转速rpm[2..3] | 电流[4..5] | 温度[6] | 保留[7]
 */
void DJI3508Motor_ParaHandle(motor_t *mot, uint8_t adata[])
{
    if (mot == NULL || adata == NULL) return;

    if (mot->feedback.FrameCounter == 0U)
    {
        Motor_ResetRuntime(mot);
    }

    mot->feedback.FrameCounter++;

    mot->feedback.Mechanical_Angle[0] = (uint16_t)(((uint16_t)adata[0] << 8) | adata[1]);
    mot->feedback.RealSpeed          = (int16_t)(((uint16_t)adata[2] << 8) | adata[3]);
    mot->feedback.Current            = (int16_t)(((uint16_t)adata[4] << 8) | adata[5]);
    mot->feedback.Temperature        = (int16_t)(int8_t)adata[6];

    //机械角度换算，并处理0/2PI过零点
    float raw_angle = ((float)mot->feedback.Mechanical_Angle[0] / 8192.0f) * 2.0f * PI;

    float delta_angle = raw_angle - mot->initangle;
    if (delta_angle > PI)
    {
        mot->realcirnum--;
    }
    else if (delta_angle < -PI)
    {
        mot->realcirnum++;
    }
    mot->initangle = raw_angle;
    mot->realangle = ((float)mot->realcirnum * 2.0f * PI) + raw_angle;

    /*
     * C620 反馈的是转子 rpm。实测本车 C620 的转速符号与电流指令符号相反：
     * 如果反馈和输出同时乘 dir，速度环会变成正反馈（三轮反转后触发方向故障/停转）。
     * 因此反馈保持 C620 原始符号，只在输出电流上乘 dir 做换向。
     */
    float speed_rad_s = ((float)mot->feedback.RealSpeed / 60.0f) * 2.0f * PI;
    mot->realrotationrate = speed_rad_s / (float)mot->Reductionratio;
}

//速度环：目标转速(rad/s) -> 电流值
void DJI3508Control(void)
{
    for (int i = 0; i < 3; i++)
    {
        motor_t *mot = &DJI3508[i];
        if (mot->speedPID == NULL) continue;

        float pid_out = PID_Calculate(mot->speedPID, mot->targetrotationrate, mot->realrotationrate);
        pid_out *= (float)mot->dir;     //PID在机构坐标系，输出到电机要乘方向

        if (pid_out > 16000.0f)  pid_out = 16000.0f;
        if (pid_out < -16000.0f) pid_out = -16000.0f;

        mot->out = (int16_t)pid_out;
    }
}

//打包3个电流值到0x200一帧（大端，符合 C620 协议），第4路填0
void DJI3508Send(QueueHandle_t can_tx_queue)
{
    if (can_tx_queue == NULL) return;

    CAN_TxFrame_t tx_frame;
    memset(&tx_frame, 0, sizeof(tx_frame));

    tx_frame.id = SHOOTER_FRIC_TX_ID;
    tx_frame.is_extended = 0;
    tx_frame.dlc = 8U;

    for (int i = 0; i < 3; i++)
    {
        /*
         * motor_t.out 是 float；必须先从 float 转成有符号 int16，再取低 16 位。
         * 直接 (uint16_t)负float 在 ArmClang 会生成 VCVT.U32.F32，负数被饱和成 0：
         * 反向后 out 为负（截图里是 -3413），发出去的电流却变成 0，三轮就不转。
         */
        int16_t current_signed = (int16_t)DJI3508[i].out;
        uint16_t current = (uint16_t)current_signed;

        tx_frame.data[i * 2]     = (uint8_t)((current >> 8) & 0xFFU);
        tx_frame.data[i * 2 + 1] = (uint8_t)(current & 0xFFU);
    }

    tx_frame.data[6] = 0U;
    tx_frame.data[7] = 0U;

    Safety_ReportCanQueueTx(SHOOTER_FRIC_CAN_INDEX,
                            xQueueSend(can_tx_queue, &tx_frame, 0U) == pdPASS);
}

//释放：电流置0（自由滑行），清PID，目标转速归零
void DJI3508Release(void)
{
    for (int i = 0; i < 3; i++)
    {
        if (DJI3508[i].speedPID != NULL) PID_Reset(DJI3508[i].speedPID);
        DJI3508[i].targetrotationrate = 0.0f;
        DJI3508[i].out = 0;
    }
}

/*
 * 摩擦轮堵转保护
 *   判据：电流指令已经接近饱和，但转子几乎不转，并持续 DJI3508_STALL_CNT 个周期。
 *         （按 1ms 周期调用，计数单位即 ms）
 *   3 个电机共用 0x200 发送，protect 与 Safety 明细位只记在真正堵转的那一路上；
 *   三路同属发射机构安全域，由 Safety 统一要求三路一起停止。
 *   不再自动解除：锁存由 Safety 保存，只能人工复位。
 */
static const uint32_t k_dji3508_stall_detail[3] = {
    SAFETY_DETAIL_FRIC_STALL_L, SAFETY_DETAIL_FRIC_STALL_R, SAFETY_DETAIL_FRIC_STALL_U
};
static uint16_t dji3508_stall_cnt[3];       //堵转持续计数
static uint32_t dji3508_last_frame[3];      //上一帧反馈计数，用来判断反馈是否更新

bool DJI3508_StallPending(int idx)
{
    if (idx < 0 || idx >= 3) return false;
    return dji3508_stall_cnt[idx] != 0U;
}

void DJI3508_Judge(void)
{
    for (int i = 0; i < 3; i++)
    {
        motor_t *mot = &DJI3508[i];

        float   current_cmd;
        float   speed;
        //没有新反馈(丢帧)时不判断，避免拿旧数据误判
        if (mot->feedback.FrameCounter == dji3508_last_frame[i]) continue;
        dji3508_last_frame[i] = mot->feedback.FrameCounter;
        current_cmd = mot->out;
        speed = mot->realrotationrate;
        if (current_cmd < 0.0f) current_cmd = -current_cmd;
        if (speed < 0.0f)       speed = -speed;
        //堵转：电流给得很大，转速却一直起不来
        if ((current_cmd >= DJI3508_STALL_CURRENT) && (speed <= DJI3508_STALL_SPEED))
        {
            if (dji3508_stall_cnt[i] < DJI3508_STALL_CNT) dji3508_stall_cnt[i]++;
            if (dji3508_stall_cnt[i] >= DJI3508_STALL_CNT)
            {
                mot->protect = 1U;
                Safety_Latch(k_dji3508_stall_detail[i]);
            }
        }
        else
        {
            dji3508_stall_cnt[i] = 0U;
        }
    }
}
