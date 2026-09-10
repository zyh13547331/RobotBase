#include "motor_drive.h"

void Motor_Init(Motor_HandleTypeDef* motor) {
    Motor_SetPWM(motor, 0);

    GPIO_InitTypeDef GPIO_InitStruct;
    GPIO_InitStruct.GPIO_Pin = motor->dir1_pin;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_OUT;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStruct.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStruct.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(motor->dir1_port, &GPIO_InitStruct);

    GPIO_InitStruct.GPIO_Pin = motor->dir2_pin;
    GPIO_Init(motor->dir2_port, &GPIO_InitStruct);

    GPIO_ResetBits(motor->dir1_port, motor->dir1_pin);
    GPIO_ResetBits(motor->dir2_port, motor->dir2_pin);

    motor->encoder_count = 0;
    motor->last_encoder_count = 0;
    motor->last_raw = 0;
    motor->dir_current = 0;
    motor->speed_rps = 0.0f;
    motor->speed_rpm = 0.0f;
    TIM_SetCounter(motor->encoder_tim, 0);
    TIM_Cmd(motor->encoder_tim, ENABLE);
}

void Motor_SetPWM(Motor_HandleTypeDef* motor, int32_t pwm) {
    // 空指针防护：异常可能在电机句柄填充之前发生，
    // Fault_Common() 会无条件调用安全停车，这里必须能安全空跑
    if (motor == 0 || motor->pwm_tim == 0) return;

    if (pwm < 0) pwm = 0;
    if (pwm > motor->pwm_period) pwm = motor->pwm_period;
    switch (motor->pwm_channel) {
        case TIM_Channel_1: TIM_SetCompare1(motor->pwm_tim, pwm); break;
        case TIM_Channel_2: TIM_SetCompare2(motor->pwm_tim, pwm); break;
        case TIM_Channel_3: TIM_SetCompare3(motor->pwm_tim, pwm); break;
        case TIM_Channel_4: TIM_SetCompare4(motor->pwm_tim, pwm); break;
        default: break;
    }
}

void Motor_SetDirection(Motor_HandleTypeDef* motor, int8_t dir) {
    if (motor == 0 || motor->dir1_port == 0 || motor->dir2_port == 0) return;

    if (dir == 1) {
        GPIO_SetBits(motor->dir1_port, motor->dir1_pin);
        GPIO_ResetBits(motor->dir2_port, motor->dir2_pin);
    } else if (dir == -1) {
        GPIO_ResetBits(motor->dir1_port, motor->dir1_pin);
        GPIO_SetBits(motor->dir2_port, motor->dir2_pin);
    } else {
        // dir=0：刹车（两个方向脚拉低）。具体是刹车还是滑行取决于驱动器输入语义，
        // 必须对照驱动器手册确认；见验收清单“驱动器输入语义”一项。
        GPIO_ResetBits(motor->dir1_port, motor->dir1_pin);
        GPIO_ResetBits(motor->dir2_port, motor->dir2_pin);
    }
    motor->dir_current = (uint8_t)dir;
}

void Motor_StopPWM(Motor_HandleTypeDef* motor) {
    Motor_SetPWM(motor, 0);
}

void Motor_Brake(Motor_HandleTypeDef* motor) {
    Motor_SetPWM(motor, 0);      // 先断功率，再动方向脚
    Motor_SetDirection(motor, 0);
}

void Motor_SafeStop(Motor_HandleTypeDef* motor) {
    // 安全停车：不做 PID，不保留旧方向，不依赖任何上层状态。
    // 注意：PWM=0 与方向脚归零之间不要插入任何可能被打断的等待。
    Motor_Brake(motor);
}

void Motor_UpdateEncoder(Motor_HandleTypeDef* motor) {
    // 用带符号 16 位差值解开计数回绕（单次采样间隔内增量远小于 32768）
    // 适用于 16 位(TIM3)与 32 位(TIM2)编码器定时器，累计为 32 位不溢出
    uint16_t raw;
    int16_t  delta;

    if (motor == 0 || motor->encoder_tim == 0) return;

    raw = (uint16_t)TIM_GetCounter(motor->encoder_tim);
    delta = (int16_t)(raw - motor->last_raw);
    motor->last_raw = raw;
    motor->encoder_count += delta;   // 32 位累计，方向向后为负
}

void Motor_ComputeSpeed(Motor_HandleTypeDef* motor, float dt_sec, uint32_t counts_per_rev) {
    int32_t delta;
    if (dt_sec <= 0.0f || counts_per_rev == 0u) return;

    delta = motor->encoder_count - motor->last_encoder_count;
    motor->last_encoder_count = motor->encoder_count;
    motor->speed_rps = (float)delta / ((float)counts_per_rev * dt_sec);
    motor->speed_rpm = motor->speed_rps * 60.0f;
}
