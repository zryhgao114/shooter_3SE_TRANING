#include "PID.h"

// 初始化 PID 参数
void PID_Init(pid_type *pid, float kp, float ki, float kd, float out_max, float int_max, float filter)
{
    if(pid == 0) return;
    
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;

    pid->filter_param = filter;
    pid->forfeed_param = 0.0f;
    pid->forfeed = 0.0f;
    
    pid->target = 0.0f;
    pid->measure = 0.0f;
    
    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->prev_error = 0.0f;
    
    pid->integral = 0.0f;
    pid->integral_max = int_max;
    
    pid->output = 0.0f;
    pid->output_max = out_max;
    pid->integral_sep = 0.0f;
}

// 位置式 PID 计算（带抗积分饱和）
float PID_Calculate(pid_type *pid, float target, float measure)
{
    if(pid == 0) return 0.0f;

    pid->target = target;
    pid->measure = measure;
    
    // 1. 计算误差与 P/D 项
    pid->error = pid->target - pid->measure;
    float p_out = pid->kp * pid->error;
    float d_out = pid->kd * (pid->filter_param * (pid->last_error - pid->prev_error) + (1 - pid->filter_param) * (pid->error - pid->last_error));
    //微分低通滤波器

    // 2. 抗积分饱和：ki==0 时不积分；输出已达限幅且误差同向时停止积分
    if (pid->ki == 0.0f)
    {
        pid->integral = 0.0f;
    }
    else if (pid->integral_sep > 0.0f &&
             (pid->error > pid->integral_sep || pid->error < -pid->integral_sep) &&
             (pid->error * pid->integral < 0.0f))
    {
        /* 大误差且与积分反号：过冲后积分立即清零，不再慢慢退积分造成来回震荡；
         * 同号时照常积分，卡住/重载时仍能推到输出上限 */
        pid->integral = 0.0f;
    }
    else
    {
        float next_integral = pid->integral + pid->error;
        if (next_integral > pid->integral_max)  next_integral = pid->integral_max;
        if (next_integral < -pid->integral_max) next_integral = -pid->integral_max;

        float raw_out = p_out + (pid->ki * next_integral) + d_out;
        if (!((raw_out > pid->output_max && pid->error > 0.0f) ||
              (raw_out < -pid->output_max && pid->error < 0.0f)))
        {
            pid->integral = next_integral;
        }
    }
    
    // 3. 计算输出 (P + I + D + forword_feed)
    pid->output = p_out + (pid->ki * pid->integral) + d_out + pid->forfeed_param * pid->forfeed;
                  
    // 4. 记录上次误差
    pid->prev_error = pid->last_error;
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