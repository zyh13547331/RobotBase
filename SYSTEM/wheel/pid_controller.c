#include "pid_controller.h"
#include <math.h>

/**
  * @brief  初始化 PID 控制器 (清空积分项)
  * @param  pid: PID 句柄指针
  */
void PID_Init(PID_HandleTypeDef *pid) {
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->output = 0.0f;
}

/**
  * @brief  PID 计算 (位置式 PID)
  * @param  pid:       PID 句柄指针
  * @param  measured:  当前测量值 (编码器反馈转速)
  * @retval PID 输出值 (PWM 占空比)
  */
float PID_Update(PID_HandleTypeDef *pid, float measured) {
    float error = pid->setpoint - measured;      // 计算误差
    float p_term = pid->Kp * error;              // 比例项

    // 抗积分饱和：仅在输出未达到限幅时才累加积分，避免积分无界累积导致失控
    if (pid->output < pid->output_max && pid->output > pid->output_min) {
        pid->integral += error * pid->dt;        // 积分累积
        // 积分限幅：使积分项最大可补满整个输出量程
        // （限幅过小会导致稳态误差无法收敛，转速追不上目标值）
        float i_lim = (pid->Ki > 0.0001f) ? (pid->output_max / pid->Ki) : pid->output_max;
        if (pid->integral >  i_lim) pid->integral =  i_lim;
        if (pid->integral < -i_lim) pid->integral = -i_lim;
    }
    float i_term = pid->Ki * pid->integral;      // 积分项

    float d_term = pid->Kd * (error - pid->prev_error) / pid->dt; // 微分项

    pid->output = p_term + i_term + d_term;      // 计算总输出
    pid->prev_error = error;                     // 保存本次误差

    // 输出限幅
    if (pid->output > pid->output_max) pid->output = pid->output_max;
    if (pid->output < pid->output_min) pid->output = pid->output_min;

    return pid->output;
}

/**
  * @brief  重置 PID (清空所有历史数据)
  */
void PID_Reset(PID_HandleTypeDef *pid) {
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->output = 0.0f;
}
