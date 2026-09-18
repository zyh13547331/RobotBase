#include "ultrasonic.h"
#include "delay.h"
#include "timer_config.h"   // time_ms
#include <string.h>

// ============================================================
// HC-SR04 驱动（TIM4 输入捕获测 Echo 脉宽）
//   三路共用 TIM4，1MHz 计数；主循环由 Ultrasonic_Update 轮询调度。
//   每路每轮连测 US_SAMPLES_PER_SHOT 次，中值滤波后输出(cm)。
//   超时/超量程/毛刺样本统一记为 0xFFFF，整轮中值若为 0xFFFF 则判无效。
//
//   边沿判定（2026-09 重写）：
//     旧实现靠在 ISR 里读 GPIO 电平判断是上升还是下降，ISR 稍晚于窄脉冲
//     就会误判。现在改为【捕获事件状态机】：
//       每个测量开始前把极性置为 Rising 且 edge_state=0；
//       第 1 次捕获必然是上升沿，置为 Falling 且 edge_state=1；
//       第 2 次捕获必然是下降沿（硬件已按极性过滤）。
//     GPIO 电平只做交叉校验，不再作为判定依据。
// ============================================================

// ====== 内部状态 ======
typedef struct {
    uint8_t  state;              // 0=空闲 1=测量中
    uint8_t  edge_state;         // 0=等待上升沿 1=等待下降沿
    volatile uint16_t rising_us;    // 上升沿计数值
    volatile uint16_t pulse_us;     // ISR 测得的 Echo 脉宽(us)
    volatile uint8_t  pulse_ready;  // 1=本次已捕获完整脉宽（或已判为异常）
    uint16_t trig_us;               // 触发时刻计数值
    uint16_t samples[US_SAMPLES_PER_SHOT]; // 每轮样本；0xFFFF=超量程/无效
    uint8_t  sample_count;
    uint16_t distance_cm;           // 最新滤波输出
    uint8_t  data_valid;
    uint32_t round_count;           // 已完成的测量轮数（供上层判断数据新鲜度）
    uint32_t last_round_tick;       // 最近一轮完成时的系统节拍
    uint32_t timeout_count;         // 无回波/超时次数
    uint32_t bad_pulse_count;       // 脉宽不合理次数
    uint8_t  bad_rounds;            // 连续无效轮数
    uint16_t skip_rounds;           // 剩余跳过轮数（坏路暂时避开）
} US_Handle_t;

static US_Handle_t us_handles[US_COUNT];
static uint8_t current_index = 0;
static uint8_t initialized = 0;
static uint32_t us_resync_count = 0;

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
// TIM_ICInit 内部对 TIM4->CCER 做"读-改-写"（清本通道 CCxP 位再置新极性），
// 而 CCER 是三路共用的。本函数会被两个上下文调用：
//   主循环 Ultrasonic_Update -> US_ArmRising -> 这里
//   TIM4 捕获中断 Ultrasonic_TimerIRQ -> 这里
// 不加临界区时，主循环改 CH1 极性期间被 ISR 抢占改 CH2，后写的会丢掉前者的位，
// 导致某一路以错误极性武装 -> 漏捕获/错边沿 -> 距离数据抖动或整路无效。
// 超声是"近障碍停车"的唯一输入，所以这里必须互斥。
static void US_SetPolarity(uint8_t idx, uint16_t polarity) {
    TIM_ICInitTypeDef ic;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    ic.TIM_Channel = echo_ch[idx];
    ic.TIM_ICPolarity = polarity;
    ic.TIM_ICSelection = TIM_ICSelection_DirectTI;
    ic.TIM_ICPrescaler = TIM_ICPSC_DIV1;
    ic.TIM_ICFilter = 8;                 // 输入滤波，抗毛刺
    TIM_ICInit(US_TIM, &ic);

    if (!primask) __enable_irq();
}

// 每轮测量开始前调用：重新武装为“等待上升沿”，并清掉可能残留的捕获标志
// 整个"改状态 + 改极性 + 清标志"序列必须原子：否则 ISR 可能在本序列中间
// 处理一次残留捕获，把 edge_state 置 1、极性改成 Falling，随后这里再改回
// Rising，造成"状态与硬件极性不一致"，下一次下降沿会被当成上升沿。
static void US_ArmRising(uint8_t idx) {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    us_handles[idx].edge_state = 0;
    US_SetPolarity(idx, TIM_ICPolarity_Rising);
    TIM_ClearITPendingBit(US_TIM, echo_it[idx]);

    if (!primask) __enable_irq();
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

    // 重新武装：从“等待上升沿”开始，清掉可能残留的捕获标志
    US_ArmRising(index);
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

    // 坏路跳过：连续多轮无有效回波的路暂时避开，
    // 否则一路坏掉会把整个巡检周期拖长（每轮最多 3×30ms）
    if (h->state == 0 && h->skip_rounds > 0u) {
        h->skip_rounds--;
        h->data_valid = 0;
        current_index = (uint8_t)((current_index + 1) % US_COUNT);
        return;
    }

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
        // 有效脉宽 116~23200us（约 2~400cm）；毛刺/越界样本记为无效
        if (p >= US_MIN_PULSE_US && p <= US_MAX_PULSE_US) {
            h->samples[h->sample_count] = p / 58u;   // us -> cm
        } else {
            h->samples[h->sample_count] = 0xFFFF;    // 无效样本
            h->bad_pulse_count++;
        }
        h->pulse_ready = 0;
        h->state = 0;
        h->sample_count++;
    } else if ((uint16_t)(now - h->trig_us) >= US_TIMEOUT_US) {
        // 超时：无回波，或回波未在时限内结束
        h->samples[h->sample_count] = 0xFFFF;
        h->timeout_count++;
        h->state = 0;
        h->sample_count++;
        // 重新武装，清掉可能残留的捕获标志，避免跨轮错位
        US_ArmRising(current_index);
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
        h->data_valid = (b != 0xFFFF) ? 1u : 0u;
        h->sample_count = 0;
        h->round_count++;
        h->last_round_tick = time_ms;   // 只要轮次推进就刷新（与“有无回波”无关）

        // 连续无效轮数达上限则暂吇该路
        if (h->data_valid) {
            h->bad_rounds = 0;
        } else if (h->bad_rounds < 0xFFu) {
            h->bad_rounds++;
            if (h->bad_rounds >= (uint8_t)US_BAD_ROUNDS_LIMIT) {
                h->bad_rounds = 0;
                h->skip_rounds = (uint16_t)US_SKIP_ROUNDS;
            }
        }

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

// 该路最近一轮完成时的系统节拍。注意：超时/无回波也算“完成一轮”，
// 所以这个值反映的是“采样调度是否还活着”，而不是“是否有回波”。
uint32_t Ultrasonic_GetLastRoundTick(uint8_t index) {
    if (index >= US_COUNT) return 0;
    return us_handles[index].last_round_tick;
}

void Ultrasonic_GetStats(Ultrasonic_Stats_t *st) {
    uint8_t i;
    if (st == 0) return;
    for (i = 0; i < US_COUNT; i++) {
        st->round_count[i]     = us_handles[i].round_count;
        st->timeout_count[i]   = us_handles[i].timeout_count;
        st->bad_pulse_count[i] = us_handles[i].bad_pulse_count;
        st->data_valid[i]      = us_handles[i].data_valid;
        st->distance_cm[i]     = us_handles[i].data_valid ? us_handles[i].distance_cm : 0xFFFF;
    }
    st->resync_count = us_resync_count;
}

// ====== TIM4 捕获中断（由 stm32f4xx_it.c 的 TIM4_IRQHandler 转发） ======
// 边沿类型由【捕获事件状态机】决定，不再靠读 GPIO 电平判断；
// GPIO 电平仅做一次交叉校验，发现错过整个脉冲时重新同步。
void Ultrasonic_TimerIRQ(void) {
    uint8_t i;
    uint32_t cap;
    US_Handle_t* h;

    for (i = 0; i < US_COUNT; i++) {
        if (TIM_GetITStatus(US_TIM, echo_it[i]) == RESET) continue;
        TIM_ClearITPendingBit(US_TIM, echo_it[i]);

        cap = US_GetCapture(i);
        h = &us_handles[i];

        if (h->edge_state == 0) {
            // 极性=Rising，硬件保证这是上升沿
            h->rising_us  = (uint16_t)cap;
            h->edge_state = 1;
            US_SetPolarity(i, TIM_ICPolarity_Falling);

            // 交叉校验：上升沿后引脚应为高。若读到低，
            // 说明 ISR 延迟垮过了整个脉冲，本次作废并重新同步
            if (GPIO_ReadInputDataBit(echo_port[i], echo_pin[i]) == Bit_RESET) {
                us_resync_count++;
                US_ArmRising(i);
            }
        } else {
            // 极性=Falling，硬件保证这是下降沿
            h->pulse_us    = (uint16_t)((uint16_t)cap - h->rising_us);  // 16 位差值自动处理回绕
            h->pulse_ready = 1;
            US_ArmRising(i);
        }
    }
}
