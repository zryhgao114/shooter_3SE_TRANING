#include "statemachine.h"
#include "Remote_Control.h"
#include "system.h"

system_state_t state;
RC_Ctrl_t now;

void StateInit(void)
{
    state.rc_state = LOCKED;
    state.shoot_state = STOP;
    state.gymba_yaw_angle_step = 0.0f;
    state.gymba_pitch_angle_step = 0.0f;
    state.shoot_speed = 0.0f;

    // 原速度映射参数（保留注释，已改用角度步长映射）：
    // state.gymba_yaw_speed = 0.0f;
    // state.gymba_pitch_speed = 0.0f;
    // state.rough_yaw_speed = ROUGH_GYMBA_YAW_SPEED;
    // state.fine_yaw_speed = FINE_GYMBA_YAW_SPEED;
    // state.rough_pitch_speed = ROUGH_GYMBA_PITCH_SPEED;
    // state.fine_pitch_speed = FINE_GYMBA_PITCH_SPEED;

    state.rough_yaw_angle_step = ROUGH_GYMBA_YAW_ANGLE_STEP;
    state.fine_yaw_angle_step = FINE_GYMBA_YAW_ANGLE_STEP;
    state.rough_pitch_angle_step = ROUGH_GYMBA_PITCH_ANGLE_STEP;
    state.fine_pitch_angle_step = FINE_GYMBA_PITCH_ANGLE_STEP;

    state.rough_yaw_feedforward = ROUGH_GYMBA_YAW_FOR_SPEED;
    state.fine_yaw_feedforward = FINE_GYMBA_YAW_FOR_SPEED;
    state.rough_pitch_feedforward = ROUGH_GYMBA_PITCH_FOR_SPEED;
    state.fine_pitch_feedforward = FINE_GYMBA_PITCH_FOR_SPEED;

    state.ready_shoot_speed = READY_SHOOT_SPEED;
    state.push_shoot_speed = PUSH_SHOOT_SPEED;
}

/* LOCKED / PROTECT / 未解锁：把所有输出状态归零。
 * 发射任务只按 shoot_state 选档，这里不复位就会出现“保护了但摩擦轮还在转”。 */
static void State_ForceStop(void)
{
    state.shoot_state        = STOP;
    state.shoot_speed        = 0.0f;
    state.gymba_yaw_angle_step   = 0.0f;
    state.gymba_pitch_angle_step = 0.0f;
    // 原速度映射参数（保留注释，已改用角度步长映射）：
    // state.gymba_yaw_speed    = 0.0f;
    // state.gymba_pitch_speed  = 0.0f;
}

void StateUpdate(void)
{
    Remote_Get(&now);
    Protect_Judge();

    //云台状态判断
    if (now.online == 0U)
    {
        state.rc_state = LOCKED;
        State_ForceStop();
    }
    else if (now.protect != 0U)
    {
        state.rc_state = PROTECT;
        State_ForceStop();
    }
    else if (now.armed == 0U)
    {
        state.rc_state = LOCKED;
        State_ForceStop();
    }
    else
    {
        switch(now.rc.s2)
        {
        case RC_SW_MID:  state.rc_state = ROUGH;  
                         state.gymba_yaw_angle_step = state.rough_yaw_angle_step;
                         state.gymba_pitch_angle_step = state.rough_pitch_angle_step; break;
        case RC_SW_DOWN: state.rc_state = FINE;  
                         state.gymba_yaw_angle_step = state.fine_yaw_angle_step;
                         state.gymba_pitch_angle_step = state.fine_pitch_angle_step; break;
        default:         state.rc_state = LOCKED;
                         State_ForceStop(); break;
        }
        //发射状态判断（S2 下=FINE 时）：s1 上1=LOAD，中2=READY，下3=PUSH
        if (state.rc_state == FINE)
        {
            if (now.rc.s1 == RC_SW_DOWN)
            {
                state.shoot_state = PUSH;
                state.shoot_speed = state.push_shoot_speed;
            }
            else if (now.rc.s1 == RC_SW_MID)
            {
                state.shoot_state = READY;
                state.shoot_speed = state.ready_shoot_speed;
            }
            else
            {
                /* s1 上(1) + s2 下(3)：LOAD，拨盘缓慢向上推弹 */
                state.shoot_state = LOAD;
                state.shoot_speed = 0.0f;
            }
        }
        else if (state.rc_state == ROUGH)
        {
            state.shoot_state = STOP;
            state.shoot_speed = 0.0f;
        }
    }
}


void Protect_Judge(void)
{
    uint8_t judge = 0U;

    for (int i = 0;i < 3;i++)
    {
        if (DJI3508[i].protect != 0U)
        {
            judge = 1U;
            break;
        }
    }

    if ((DM4310.protect != 0U) || (DM6006.protect != 0U) || (DM4310_Pitch.protect != 0U))
    {
       judge = 1U;
    }

    /* now.protect 进入本函数前已经带着 Remote_Update() 写的“双上保护”，
     * 这里只能做逻辑或，不能覆盖，否则遥控器保护会被电机判断冲掉。 */
    now.protect = (uint8_t)(((now.protect != 0U) || (judge != 0U)) ? 1U : 0U);
}
