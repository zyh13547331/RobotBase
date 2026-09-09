#ifndef __TIMER_CONFIG_H
#define __TIMER_CONFIG_H

#include "stm32f4xx.h"

// ========== 用户需填写的参数 ==========

// ===== 控制模式开关 =====
// 1: 开环测试模式（固定 PWM 转动/手动标定）
// 0: PID 闭环模式（TIM6 中断执行 PID 闭环控制）
#define OPEN_LOOP_TEST      0

// 开环测试参数
#define OPEN_LOOP_PWM       300     // 开环测试 PWM 占空比 (0~PWM_TIM_ARR)
#define OPEN_LOOP_DIR       1       // 1: 正转, -1: 反转

// ===== PWM 定时器（左右轮已整合到同一个 TIM1，同频同源）=====
// 左轮 PWM: TIM1_CH1 -> PA8
// 右轮 PWM: TIM1_CH2 -> PE11  （原 TIM4_CH1->PD12 已废弃，接线需改到 PE11）
#define PWM_TIM             TIM1                    // 左右轮 PWM 定时器
#define PWM_TIM_CLK_EN()    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE)
#define PWM_TIM_ARR         1000                    // 自动重装载值，决定 PWM 频率
#define PWM_TIM_PSC         0                       // 预分频器

// 左轮 PWM 通道/引脚 (TIM1_CH1 -> PA8)
#define PWM_LEFT_CHANNEL    TIM_Channel_1
#define PWM_LEFT_PORT       GPIOA                   // 左轮 PWM 引脚端口
#define PWM_LEFT_CH1_PIN    GPIO_Pin_8              // 左轮 PWM 引脚 (TIM1_CH1)
#define PWM_LEFT_CH1_SRC    GPIO_PinSource8         // 左轮 PWM 引脚源

// 右轮 PWM 通道/引脚 (TIM1_CH2 -> PE11)
#define PWM_RIGHT_CHANNEL   TIM_Channel_2
#define PWM_RIGHT_TIM       PWM_TIM                 // 与左轮同一个定时器
#define PWM_RIGHT_CH2_PORT  GPIOE                   // 右轮 PWM 引脚端口
#define PWM_RIGHT_CH2_PIN   GPIO_Pin_11             // 右轮 PWM 引脚 (TIM1_CH2 = PE11)
#define PWM_RIGHT_CH2_SRC   GPIO_PinSource11        // 右轮 PWM 引脚源

// 2. 左轮编码器定时器 (建议 TIM2)
#define ENC_LEFT_TIM        TIM2
#define ENC_LEFT_CLK_EN()   RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE)
#define ENC_LEFT_PORT       GPIOA
#define ENC_LEFT_PIN_CH1    GPIO_Pin_0   // TIM2_CH1 (PA0)
#define ENC_LEFT_PIN_CH2    GPIO_Pin_1   // TIM2_CH2 (PA1)
#define ENC_LEFT_AF         GPIO_AF_TIM2

// 3. 右轮编码器定时器 (建议 TIM3)
#define ENC_RIGHT_TIM       TIM3
#define ENC_RIGHT_CLK_EN()  RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE)
#define ENC_RIGHT_PORT      GPIOB
#define ENC_RIGHT_PIN_CH1   GPIO_Pin_4   // TIM3_CH1 (PB4)
#define ENC_RIGHT_PIN_CH2   GPIO_Pin_5   // TIM3_CH2 (PB5)
#define ENC_RIGHT_AF        GPIO_AF_TIM3

// 4. 系统定时器 (10ms 中断) 建议 TIM6 或 TIM7
#define SYS_TIM             TIM6
#define SYS_TIM_CLK_EN()    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM6, ENABLE)
#define SYS_TIM_IRQn        TIM6_DAC_IRQn
#define SYS_TIM_IRQHandler  TIM6_DAC_IRQHandler
#define SYS_TIM_PSC         (16800 - 1)  // 计数频率 = 168MHz / 16800 = 10kHz (0.1ms)
#define SYS_TIM_ARR         (100 - 1)    // 计数 100 次 = 10ms

// 5. 可选额外系统定时器 (如 TIM7 或 TIM5)
// #define EXTRA_TIM           TIM7
// #define EXTRA_TIM_CLK_EN()  RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM7, ENABLE)
// #define EXTRA_TIM_IRQn      TIM7_IRQn

// ========== 函数声明 ==========

void Timer_PWM_Init(void);
void Timer_Encoder_Init(TIM_TypeDef* TIMx, GPIO_TypeDef* GPIOx, uint16_t pin_ch1, uint16_t pin_ch2, uint8_t AF);
void Timer_System_Init(void);
// void Timer_Extra_Init(void); // 如需额外定时器

// 电机方向引脚
#define LEFT_DIR1_PORT      GPIOB
#define LEFT_DIR1_PIN       GPIO_Pin_12
#define LEFT_DIR2_PORT      GPIOB
#define LEFT_DIR2_PIN       GPIO_Pin_13

#define RIGHT_DIR1_PORT     GPIOB
#define RIGHT_DIR1_PIN      GPIO_Pin_14
#define RIGHT_DIR2_PORT     GPIOB
#define RIGHT_DIR2_PIN      GPIO_Pin_15

// ===== 轮速标定 =====
// 实测：轮子转 1 圈 = 1456 counts（手转一整圈的计数差，以实测为准）
// 1456 = 13×4×28：编码器实际约 13 线/电机轴转 × TI12 四倍频 × 减速比 28
#define WHEEL_COUNTS_PER_REV  1456
#define WHEEL_DIAMETER_MM     65     // TODO: 轮子外径(mm)，用于换算 mm/s / m/s，请按实际填写

// ===== PID 参数（速度控制）=====
// 控制反馈与目标统一用 counts/s；轮速换算关系：
//   rps  = counts/s ÷ WHEEL_COUNTS_PER_REV
//   mm/s = rps × π × WHEEL_DIAMETER_MM
// PID 输出为 PWM(0~PWM_TIM_ARR)，输出>0 正转，<0 反转
// 注意：KP/KI 需按速度量级标定，此处为初值，请实测整定
#define PID_LEFT_SPEED_RPS    2.0f                        // 目标轮速（转/秒）→ 2912 counts/s
#define PID_LEFT_KP           0.30f
#define PID_LEFT_KI           0.10f
#define PID_LEFT_KD           0.0f
#define PID_LEFT_SETPOINT     (PID_LEFT_SPEED_RPS * WHEEL_COUNTS_PER_REV)   // = SPEED_RPS×1456

#define PID_RIGHT_SPEED_RPS   2.0f                        // 目标轮速（转/秒）→ 2912 counts/s
#define PID_RIGHT_KP          0.30f
#define PID_RIGHT_KI          0.10f
#define PID_RIGHT_KD          0.0f
#define PID_RIGHT_SETPOINT    (PID_RIGHT_SPEED_RPS * WHEEL_COUNTS_PER_REV)  // = SPEED_RPS×1456

#endif
