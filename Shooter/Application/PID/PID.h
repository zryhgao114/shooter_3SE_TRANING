#ifndef _PID_H_
#define _PID_H_

#include <stdint.h>

// 定义 PID 类型
typedef struct
{
    float kp;
    float ki;
    float kd;

    float filter_param; //微分滤波器参数
    float forfeed_param;//前馈系数
    float forfeed;      //前馈值

    float target;       // 目标值
    float measure;      // 实际测量值

    float error;        // 当前误差
    float last_error;   // 上次误差
    float prev_error;   // 上上次误差 (用于不完全微分或增量式)//

    float integral;     // 积分项
    float integral_max; // 积分限幅

    float output;       // 输出值
    float output_max;   // 输出限幅

    float integral_sep; // |误差| 超过它且与积分反号时清零积分；<=0 关闭

} pid_type;

// 函数声明
void  PID_Init(pid_type *pid, float kp, float ki, float kd, float out_max, float int_max, float filter);
float PID_Calculate(pid_type *pid, float target, float measure);
void  PID_Reset(pid_type *pid);

#endif
