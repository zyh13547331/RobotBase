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

// ===== 控制周期：全工程唯一真值（改这里即可）=====
// 时钟推导（F407, HSE=8MHz, PLL_M=8, PLL_N=336, PLL_P=2）：
//   SYSCLK = HCLK = 168MHz,  APB1 = HCLK/4 = 42MHz,  APB2 = HCLK/2 = 84MHz
//   APBx 分频 != 1 时定时器时钟 = APBxClk x2：
//     TIM1(PWM) / TIM4(超声) 时钟 = 168MHz
//     TIM2/TIM3(编码器) / TIM6(系统) 时钟 = 84MHz
// !! 注意 !! 早期版本把 TIM6 时钟误当成 168MHz，PSC=16800 实际得到 20ms 而非 10ms。
#define CTRL_TICK_MS        10u                     // 控制/上报周期 (ms) = 100Hz
#define CTRL_DT_S           (0.001f * (float)CTRL_TICK_MS)
#define CTRL_TICK_HZ        (1000u / CTRL_TICK_MS)

// 定时常量（供 init 与自检共用）
#define TIM6_INPUT_HZ       (84000000u)             // TIM6 计数时钟 = 84MHz
#define SYS_TIM_TICK_HZ     (10000u)                // 分频后计数频率 = 10kHz

// 系统节拍：TIM6 ISR 每 CTRL_TICK_MS 递增一次；单调递增、永不回零。
// 32 位读写是原子的，可直接在中断/主循环同时访问。
extern volatile uint32_t time_ms;

// ===== PWM 定时器（左右轮已整合到同一个 TIM1，同频同源）=====
// 左轮 PWM: TIM1_CH1 -> PA8
// 右轮 PWM: TIM1_CH2 -> PE11  （原 TIM4_CH1->PD12 已废弃，接线需改到 PE11）
// 实际 PWM 频率 = 168MHz / (PSC+1) / (ARR+1) = 167.8kHz
// TODO(硬件待确认)：该频率是否在驱动器允许范围内，需按驱动器数据手册与温升实测确认；
//                  若需降低，改 ARR(如 4199 -> 40kHz)后必须重新标定 PID 输出量程。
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

// 4. 系统定时器（CTRL_TICK_MS 中断）建议 TIM6 或 TIM7
#define SYS_TIM             TIM6
#define SYS_TIM_CLK_EN()    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM6, ENABLE)
#define SYS_TIM_IRQn        TIM6_DAC_IRQn
#define SYS_TIM_IRQHandler  TIM6_DAC_IRQHandler
// 84MHz / 8400 = 10kHz (0.1ms)；计数 100 次 = 10ms = 100Hz
#define SYS_TIM_PSC         ((TIM6_INPUT_HZ / SYS_TIM_TICK_HZ) - 1u)        // = 8400 - 1
#define SYS_TIM_ARR         ((SYS_TIM_TICK_HZ / CTRL_TICK_HZ) - 1u)         // = 100 - 1
// 编译期校验：若分频不整除会悄悄改变控制周期，这里直接报错
typedef char timer_cfg_psc_ok[(TIM6_INPUT_HZ % SYS_TIM_TICK_HZ) == 0u ? 1 : -1];
typedef char timer_cfg_arr_ok[(SYS_TIM_TICK_HZ % CTRL_TICK_HZ) == 0u ? 1 : -1];
typedef char timer_cfg_psc_range_ok[((TIM6_INPUT_HZ / SYS_TIM_TICK_HZ) <= 65536u) ? 1 : -1];

// 5. 可选额外系统定时器 (如 TIM7 或 TIM5)
// #define EXTRA_TIM           TIM7
// #define EXTRA_TIM_CLK_EN()  RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM7, ENABLE)
// #define EXTRA_TIM_IRQn      TIM7_IRQn

// ========== 函数声明 ==========

void Timer_PWM_Init(void);
void Timer_Encoder_Init(TIM_TypeDef* TIMx, GPIO_TypeDef* GPIOx, uint16_t pin_ch1, uint16_t pin_ch2, uint8_t AF);
// 两段式：Timer_System_Init() 只配时基（不产生中断、不开 NVIC）；
// Timer_System_Start() 在电机句柄/PID/安全状态全部就绪后才清 UIF 并使能中断与计数。
void Timer_System_Init(void);
void Timer_System_Start(void);
void Timer_TickHook(void);          // 由 TIM6 ISR 每拍调用（实测周期用）
// 用 DWT 周期计数实测 TIM6 中断间隔
uint32_t Timer_GetMeasuredTickMs(void);
uint32_t Timer_GetMeasuredTickNs(void);
uint32_t Timer_GetMeasuredTickCount(void);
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

// ===== 轮速单位换算（全工程共用，避免各处重复定义）=====
//   rps     = counts/s ÷ WHEEL_COUNTS_PER_REV
//   counts/s = mm/s × WHEEL_COUNTS_PER_REV / (π × 轮径)
#define WHEEL_CIRC_MM         (3.14159265f * (float)WHEEL_DIAMETER_MM)
#define WHEEL_COUNTS_TO_MMPS(c)  ((float)(c) * WHEEL_CIRC_MM / (float)WHEEL_COUNTS_PER_REV)
#define WHEEL_MMPS_TO_COUNTS(v)  ((float)(v) * (float)WHEEL_COUNTS_PER_REV / WHEEL_CIRC_MM)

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

// PID 微分/积分时间尺度统一取控制周期，避免时基与 dt 不一致
#define PID_DT                CTRL_DT_S

#endif
