#include "ultrasonic.h"
#include "delay.h"
#include <string.h>

// ============================================================
// HC-SR04 驱动（TIM4 输入捕获测 Echo 脉宽）
//   三路共用 TIM4，1MHz 计数；主循环由 Ultrasonic_Update 轮询调度。
//   每路每轮连测 US_SAMPLES_PER_SHOT 次，中值滤波后输出(cm)。
//   超时/超量程/毛刺样本统一记为 0xFFFF，整轮中值若为 0xFFFF 则判无效。
// ============================================================

// ====== 内部状态 ======
typedef struct {
    uint8_t  state;              // 0=空闲 1=测量中
    volatile uint16_t rising_us;    // 上升沿计数值
    volatile uint16_t pulse_us;     // ISR 测得的 Echo 脉宽(us)
    volatile uint8_t  pulse_ready;  // 1=本次已捕获完整脉宽
    uint16_t trig_us;               // 触发时刻计数值
    uint16_t samples[US_SAMPLES_PER_SHOT]; // 每轮样本；0xFFFF=超量程/无效
    uint8_t  sample_count;
    uint16_t distance_cm;           // 最新滤波输出
    uint8_t  data_valid;
    uint32_t round_count;           // 已完成的测量轮数（供上层判断数据新鲜度）
} US_Handle_t;

static US_Handle_t us_handles[US_COUNT];
static uint8_t current_index = 0;
static uint8_t initialized = 0;

// ====== 每路硬件映射（0=左 1=中 2=右） ======
static GPIO_TypeDef* const trig_port[US_COUNT] = { TRIG_LEFT_PORT, TRIG_CENTER_PORT, TRIG_RIGHT_PORT };
static const uint16_t      trig_pin [US_COUNT] = { TRIG_LEFT_PIN, TRIG_CENTER_PIN, TRIG_RIGHT_PIN };
static GPIO_TypeDef* const echo_port[US_COUNT] = { ECHO_LEFT_PORT, ECHO_CENTER_PORT, ECHO_RIGHT_PORT };
static const uint16_t      echo_pin [US_COUNT] = { ECHO_LEFT_PIN, ECHO_CENTER_PIN, ECHO_RIGHT_PIN };
static const uint16_t      echo_ch  [US_COUNT] = { ECHO_LEFT_CHANNEL, ECHO_CENTER_CHANNEL, ECHO_RIGHT_CHANNEL };
static const uint16_t      echo_it  [US_COUNT] = { TIM_IT_CC1, TIM_IT_CC2, TIM_IT_CC3 };

// ====== GPIO 初始化 ======
static void US_GPIO_Init(void) {
    GPIO_InitTypeDef GPIO_InitStruct;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);

    // --- Trig(PD9/10/11): 推挽输出，默认低 ---
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_OUT;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStruct.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStruct.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_InitStruct.GPIO_Pin = TRIG_LEFT_PIN | TRIG_CENTER_PIN | TRIG_RIGHT_PIN;
    GPIO_Init(GPIOD, &GPIO_InitStruct);
    GPIO_ResetBits(GPIOD, TRIG_LEFT_PIN | TRIG_CENTER_PIN | TRIG_RIGHT_PIN);

    // --- Echo(PD12/13/14): 复用功能 TIM4 输入捕获 ---
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStruct.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStruct.GPIO_PuPd = GPIO_PuPd_NOPULL;

    GPIO_InitStruct.GPIO_Pin = ECHO_LEFT_PIN;
    GPIO_PinAFConfig(ECHO_LEFT_PORT, GPIO_PinSource12, GPIO_AF_TIM4);
    GPIO_Init(ECHO_LEFT_PORT, &GPIO_InitStruct);

    GPIO_InitStruct.GPIO_Pin = ECHO_CENTER_PIN;
    GPIO_PinAFConfig(ECHO_CENTER_PORT, GPIO_PinSource13, GPIO_AF_TIM4);
    GPIO_Init(ECHO_CENTER_PORT, &GPIO_InitStruct);

    GPIO_InitStruct.GPIO_Pin = ECHO_RIGHT_PIN;
    GPIO_PinAFConfig(ECHO_RIGHT_PORT, GPIO_PinSource14, GPIO_AF_TIM4);
    GPIO_Init(ECHO_RIGHT_PORT, &GPIO_InitStruct);
}

// ====== 捕获通道工具 ======
static void US_SetPolarity(uint8_t idx, uint16_t polarity) {
    TIM_ICInitTypeDef ic;
    ic.TIM_Channel = echo_ch[idx];
    ic.TIM_ICPolarity = polarity;
    ic.TIM_ICSelection = TIM_ICSelection_DirectTI;
    ic.TIM_ICPrescaler = TIM_ICPSC_DIV1;
    ic.TIM_ICFilter = 8;                 // 输入滤波，抗毛刺
    TIM_ICInit(US_TIM, &ic);
}

static uint32_t US_GetCapture(uint8_t idx) {
    switch (echo_ch[idx]) {
        case TIM_Channel_1: return TIM_GetCapture1(US_TIM);
        case TIM_Channel_2: return TIM_GetCapture2(US_TIM);
        case TIM_Channel_3: return TIM_GetCapture3(US_TIM);
        default:            return TIM_GetCapture4(US_TIM);
    }
}

// ====== 定时器初始化（TIM4, 1MHz, 16 位） ======
static void US_TIM_Init(void) {
    US_TIM_CLK_EN();

    TIM_TimeBaseInitTypeDef TIM_BaseStruct;
    TIM_BaseStruct.TIM_Period = 0xFFFF;          // 16 位
    TIM_BaseStruct.TIM_Prescaler = 84 - 1;       // 84MHz / 84 = 1MHz (1us/tick)
    TIM_BaseStruct.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_BaseStruct.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(US_TIM, &TIM_BaseStruct);

    // 三个 Echo 通道：上升沿捕获
    US_SetPolarity(US_LEFT, TIM_ICPolarity_Rising);
    US_SetPolarity(US_CENTER, TIM_ICPolarity_Rising);
    US_SetPolarity(US_RIGHT, TIM_ICPolarity_Rising);

    // 使能三个通道捕获中断
    TIM_ITConfig(US_TIM, TIM_IT_CC1 | TIM_IT_CC2 | TIM_IT_CC3, ENABLE);

    NVIC_InitTypeDef NVIC_InitStruct;
    NVIC_InitStruct.NVIC_IRQChannel = US_TIM_IRQn;
    NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStruct.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStruct.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStruct);

    TIM_Cmd(US_TIM, ENABLE);
}

// ====== 触发指定超声波 ======
static void Ultrasonic_Trigger(uint8_t index) {
    if (index >= US_COUNT) return;
    US_Handle_t* h = &us_handles[index];

    // 确保从上升沿捕获开始（清掉可能残留的下降沿配置）
    US_SetPolarity(index, TIM_ICPolarity_Rising);
    h->pulse_ready = 0;
    h->state = 1;                          // 进入测量中

    // 10us 触发脉冲
    GPIO_ResetBits(trig_port[index], trig_pin[index]);
    delay_us(5);
    GPIO_SetBits(trig_port[index], trig_pin[index]);
    delay_us(12);                          // 10~15us 均可
    GPIO_ResetBits(trig_port[index], trig_pin[index]);

    h->trig_us = (uint16_t)TIM_GetCounter(US_TIM);  // 记录触发时刻(us)
}

// ====== 公共接口 ======
void Ultrasonic_Init(void) {
    uint8_t i;
    if (initialized) return;

    for (i = 0; i < US_COUNT; i++) {
        memset(&us_handles[i], 0, sizeof(US_Handle_t));
    }
    current_index = 0;

    US_GPIO_Init();
    US_TIM_Init();
    initialized = 1;
}

// ====== 主循环调度（约每 1ms 调用一次） ======
// 一次只测一路，连测 US_SAMPLES_PER_SHOT 次后取中值滤波并切到下一路。
void Ultrasonic_Update(void) {
    US_Handle_t* h;
    uint16_t now;

    if (!initialized) return;

    h = &us_handles[current_index];
    now = (uint16_t)TIM_GetCounter(US_TIM);

    if (h->state == 0) {
        // 保持同路相邻触发最小间隔，防上一次回波余振干扰
        if ((uint16_t)(now - h->trig_us) < US_TRIG_GAP_US) return;
        // 空闲：发起一次触发
        Ultrasonic_Trigger(current_index);
        return;
    }

    // 测量中：检查是否已完成或超时
    if (h->pulse_ready) {
        uint16_t p = h->pulse_us;
        // 有效脉宽 116~23200us（约 2~400cm）；毛刺/超量程记为无效样本
        if (p >= US_MIN_PULSE_US && p <= (US_MAX_DISTANCE_CM * 58u)) {
            h->samples[h->sample_count] = p / 58u;   // us -> cm
        } else {
            h->samples[h->sample_count] = 0xFFFF;    // 无效样本
        }
        h->pulse_ready = 0;
        h->state = 0;
        h->sample_count++;
    } else if ((uint16_t)(now - h->trig_us) >= US_TIMEOUT_US) {
        // 超时：无回波，或回波未在时限内结束
        h->samples[h->sample_count] = 0xFFFF;
        h->state = 0;
        h->sample_count++;
    } else {
        return;   // 继续等待捕获
    }

    // 一轮样本集齐：排序取中值输出
    if (h->sample_count >= US_SAMPLES_PER_SHOT) {
        uint16_t a = h->samples[0], b = h->samples[1], c = h->samples[2];
        uint16_t t;
        if (a > b) { t = a; a = b; b = t; }
        if (b > c) { t = b; b = c; c = t; }
        if (a > b) { t = a; a = b; b = t; }
        h->distance_cm = b;
        h->data_valid = (b != 0xFFFF);
        h->sample_count = 0;
        h->round_count++;
        current_index = (uint8_t)((current_index + 1) % US_COUNT);
    }
}

uint16_t Ultrasonic_GetDistance(uint8_t index) {
    if (index >= US_COUNT || !initialized) return 0xFFFF;
    if (!us_handles[index].data_valid) return 0xFFFF;
    return us_handles[index].distance_cm;
}

// 该路已完成的测量轮数。轮数不再变化 => 数据已陈旧；
// 通信层用它换算 us_age（距上次新数据的时长）。
uint32_t Ultrasonic_GetRoundCount(uint8_t index) {
    if (index >= US_COUNT) return 0;
    return us_handles[index].round_count;
}

// ====== TIM4 捕获中断（由 stm32f4xx_it.c 的 TIM4_IRQHandler 转发） ======
void Ultrasonic_TimerIRQ(void) {
    uint8_t i;
    uint32_t cap;
    US_Handle_t* h;

    for (i = 0; i < US_COUNT; i++) {
        if (TIM_GetITStatus(US_TIM, echo_it[i]) == RESET) continue;
        TIM_ClearITPendingBit(US_TIM, echo_it[i]);

        cap = US_GetCapture(i);
        h = &us_handles[i];

        if (GPIO_ReadInputDataBit(echo_port[i], echo_pin[i]) == Bit_SET) {
            // 上升沿：记录时刻，切换下降沿捕获
            h->rising_us = (uint16_t)cap;
            US_SetPolarity(i, TIM_ICPolarity_Falling);
        } else {
            // 下降沿：脉宽 = 下降 - 上升（16 位差值自动处理回绕）
            h->pulse_us = (uint16_t)((uint16_t)cap - h->rising_us);
            h->pulse_ready = 1;
            US_SetPolarity(i, TIM_ICPolarity_Rising);
        }
    }
}
