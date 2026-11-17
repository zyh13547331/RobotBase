#ifndef __ULTRASONIC_H
#define __ULTRASONIC_H

#include "stm32f4xx.h"
#include <stdint.h>

#define US_COUNT    3
#define US_LEFT     0
#define US_CENTER   1
#define US_RIGHT    2

// ================== HC-SR04 硬件配置 ==================
// 三路 Echo 接 TIM4 输入捕获（1MHz 计时），Trig 为普通 GPIO 输出
//   左: Trig=PD9   Echo=PD12 (TIM4_CH1)
//   中: Trig=PD10  Echo=PD13 (TIM4_CH2)
//   右: Trig=PD11  Echo=PD14 (TIM4_CH3)
#define US_TIM              TIM4
#define US_TIM_CLK_EN()     RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE)
#define US_TIM_IRQn         TIM4_IRQn

// Trig 输出引脚（HC-SR04 TRIG）
#define TRIG_LEFT_PORT      GPIOD
#define TRIG_LEFT_PIN       GPIO_Pin_9
#define TRIG_CENTER_PORT    GPIOD
#define TRIG_CENTER_PIN     GPIO_Pin_10
#define TRIG_RIGHT_PORT     GPIOD
#define TRIG_RIGHT_PIN      GPIO_Pin_11

// Echo 输入捕获引脚（HC-SR04 ECHO）-> TIM4
#define ECHO_LEFT_PORT      GPIOD
#define ECHO_LEFT_PIN       GPIO_Pin_12
#define ECHO_LEFT_CHANNEL   TIM_Channel_1
#define ECHO_CENTER_PORT    GPIOD
#define ECHO_CENTER_PIN     GPIO_Pin_13
#define ECHO_CENTER_CHANNEL TIM_Channel_2
#define ECHO_RIGHT_PORT     GPIOD
#define ECHO_RIGHT_PIN      GPIO_Pin_14
#define ECHO_RIGHT_CHANNEL  TIM_Channel_3

// ================== 测距/滤波参数 ==================
#define US_MAX_DISTANCE_CM  400     // 量程上限(cm)：对应脉宽上限约 23200us
#define US_TIMEOUT_US       30000   // 无回波/回波未结束超时(us)，须 < 65536
#define US_SAMPLES_PER_SHOT 3       // 每路每轮采样次数（中值滤波）
#define US_MIN_PULSE_US     116     // 最小有效脉宽(us) ≈ 2cm，低于此视为毛刺
#define US_MAX_PULSE_US     (US_MAX_DISTANCE_CM * 58u)  // 最大有效脉宽(us)，超过视为异常
#define US_TRIG_GAP_US      10000   // 同路相邻触发最小间隔(us)，防上一次回波余振干扰

// 连续多少轮无效后把该路标记为“暂不可用”，避免坏路拖慢整轮
#define US_BAD_ROUNDS_LIMIT 6
// 单路暂不可用后跳过多少轮再重试（给硬件恢复/干扰消退的机会）
#define US_SKIP_ROUNDS      10

// ================== 统计信息 ==================
typedef struct {
    uint32_t round_count[US_COUNT];     // 已完成轮数
    uint32_t timeout_count[US_COUNT];   // 无回波/超时次数
    uint32_t bad_pulse_count[US_COUNT]; // 脉宽不合理次数（疑丢边沿/干扰）
    uint32_t resync_count;              // 边沿状态机重新同步次数
    uint8_t  data_valid[US_COUNT];      // 1=当前距离有效
    uint16_t distance_cm[US_COUNT];     // 最近一次输出(cm)，0xFFFF=无效
} Ultrasonic_Stats_t;

// ================== 接口 ==================
void    Ultrasonic_Init(void);
void    Ultrasonic_Update(void);                    // 主循环周期调用（约 1~10ms）
uint16_t Ultrasonic_GetDistance(uint8_t index);      // 返回 cm；0xFFFF=无效/超量程
uint32_t Ultrasonic_GetRoundCount(uint8_t index);    // 已完成测量轮数（判断数据新鲜度）
// 该路最近一次完成测量的系统节拍(time_ms)。0 = 从未完成过。
// 安全监督器用它判定“采样是否停滞”，注意这与“无回波”是两回事。
uint32_t Ultrasonic_GetLastRoundTick(uint8_t index);
void    Ultrasonic_GetStats(Ultrasonic_Stats_t *st);
void    Ultrasonic_TimerIRQ(void);                   // TIM4 捕获中断入口（由 stm32f4xx_it.c 转发）

#endif
