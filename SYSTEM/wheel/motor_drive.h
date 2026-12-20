#ifndef __MOTOR_DRIVE_H
#define __MOTOR_DRIVE_H

#include "stm32f4xx.h"

typedef struct {
    // PWM 参数
    TIM_TypeDef* pwm_tim;       // 如 TIM1
    uint8_t pwm_channel;        // TIM_Channel_1 ~ 4
    uint32_t pwm_period;        // ARR 值，决定 PWM 频率和分辨率

    // 方向控制引脚 (两个 GPIO)
    GPIO_TypeDef* dir1_port;
    uint16_t dir1_pin;
    GPIO_TypeDef* dir2_port;
    uint16_t dir2_pin;

    // 编码器定时器 (编码器模式)
    TIM_TypeDef* encoder_tim;

    // 编码器计数（由中断/定时器更新；32 位累计值，已处理 16 位定时器回绕）
    volatile int32_t encoder_count;
    int32_t last_encoder_count;
    uint16_t last_raw;          // 上一次读到的原始计数器值（用于差分回绕处理）
    uint8_t  dir_current;       // 当前方向状态 1/-1/0（用于换向静默判断）
    uint8_t  dir_invert;        // 1 = Motor_SetDirection 输出前软件反相（适配电机装向）

    // 计算出的速度
    float speed_rps;    // 转/秒
    float speed_rpm;    // 转/分
} Motor_HandleTypeDef;

void Motor_Init(Motor_HandleTypeDef* motor);
void Motor_SetPWM(Motor_HandleTypeDef* motor, int32_t pwm);
void Motor_SetDirection(Motor_HandleTypeDef* motor, int8_t dir);  // 1:正转, -1:反转, 0:刹车
void Motor_UpdateEncoder(Motor_HandleTypeDef* motor);
// 速度换算。counts_per_rev 必须传实测标定值（WHEEL_COUNTS_PER_REV），
// 不要再依赖任何默认的 ENCODER_PPR 宏，否则单位会错。
void Motor_ComputeSpeed(Motor_HandleTypeDef* motor, float dt_sec, uint32_t counts_per_rev);

// ===== 安全停车系列 =====
// Motor_StopPWM  : 仅把 PWM 比较值清零（保留方向脚）
// Motor_Brake    : PWM 清零 + 两个方向脚拉低（刹车/滑行，取决于驱动器）
// Motor_SafeStop : 安全停车语义，等价于 Motor_Brake，用于急停/失联/故障路径
void Motor_StopPWM(Motor_HandleTypeDef* motor);
void Motor_Brake(Motor_HandleTypeDef* motor);
void Motor_SafeStop(Motor_HandleTypeDef* motor);

#endif
