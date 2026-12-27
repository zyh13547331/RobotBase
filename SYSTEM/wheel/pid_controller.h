#ifndef __PID_CONTROLLER_H
#define __PID_CONTROLLER_H

#include "stm32f4xx.h"

// PID 结构体
typedef struct {
    float Kp;       // 比例系数
    float Ki;       // 积分系数
    float Kd;       // 微分系数

    float setpoint; // 目标值
    float integral; // 积分累加
    float prev_error; // 上一次误差

    float output;   // 输出值
    float output_max; // 输出上限
    float output_min; // 输出下限

    float dt;       // 控制周期 (秒)
    float d_filt;   // FW-7：微分低通状态
} PID_HandleTypeDef;

// 函数声明
void PID_Init(PID_HandleTypeDef *pid);
float PID_Update(PID_HandleTypeDef *pid, float measured);
void PID_Reset(PID_HandleTypeDef *pid);

#endif
