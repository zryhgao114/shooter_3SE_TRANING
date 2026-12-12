#include "PID.h"

// 初始化 PID 参数
void PID_Init(pid_type *pid, float kp, float ki, float kd, float out_max, float int_max)
{
    if(pid == 0) return;
    
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    
    pid->target = 0.0f;
    pid->measure = 0.0f;
    
    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->prev_error = 0.0f;
    
    pid->integral = 0.0f;
    pid->integral_max = int_max;
    
    pid->output = 0.0f;
    pid->output_max = out_max;
}

// 位置式 PID 计算
float PID_Calculate(pid_type *pid, float target, float measure)
{
    if(pid == 0) return 0.0f;

    pid->target = target;
    pid->measure = measure;
    
    // 1. 计算误差
    pid->error = pid->target - pid->measure;
    
    // 2. 累计积分（带限幅）
    pid->integral += pid->error;
    if (pid->integral > pid->integral_max) pid->integral = pid->integral_max;
    if (pid->integral < -pid->integral_max) pid->integral = -pid->integral_max;
    
    // 3. 计算输出 (P + I + D)
    pid->output = (pid->kp * pid->error) + 
                  (pid->ki * pid->integral) + 
                  (pid->kd * (pid->error - pid->last_error));
                  
    // 4. 记录上次误差
    pid->last_error = pid->error;
    
    // 5. 输出限幅
    if (pid->output > pid->output_max) pid->output = pid->output_max;
    if (pid->output < -pid->output_max) pid->output = -pid->output_max;
    
    return pid->output;
}

// 清除积分和历史误差，退出控制或切换目标后调用，避免积分残留造成冲击
void PID_Reset(pid_type *pid)
{
    if(pid == 0) return;

    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->prev_error = 0.0f;
    pid->integral = 0.0f;
    pid->output = 0.0f;
}