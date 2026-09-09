#include "timer_config.h"

// 工具函数：将 GPIO_Pin 转换为 PinSource 值
static uint16_t GPIO_GetPinSource(uint16_t GPIO_Pin) {
    uint16_t source = 0;
    while ((GPIO_Pin & 0x01) == 0) {
        GPIO_Pin >>= 1;
        source++;
    }
    return source;
}

void Timer_PWM_Init(void) {
    // ========== 左右轮 PWM 整合到同一个 TIM1 ==========
    // 左轮: TIM1_CH1 -> PA8 ；右轮: TIM1_CH2 -> PE11（接线需将原 PD12 改接 PE11）
    PWM_TIM_CLK_EN();
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOE, ENABLE);

    GPIO_InitTypeDef GPIO_InitStruct;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_InitStruct.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStruct.GPIO_PuPd = GPIO_PuPd_NOPULL;

    // 左轮引脚 PA8 (TIM1_CH1)
    GPIO_InitStruct.GPIO_Pin = PWM_LEFT_CH1_PIN;
    GPIO_PinAFConfig(PWM_LEFT_PORT, PWM_LEFT_CH1_SRC, GPIO_AF_TIM1);
    GPIO_Init(PWM_LEFT_PORT, &GPIO_InitStruct);

    // 右轮引脚 PE11 (TIM1_CH2)
    GPIO_InitStruct.GPIO_Pin = PWM_RIGHT_CH2_PIN;
    GPIO_PinAFConfig(PWM_RIGHT_CH2_PORT, PWM_RIGHT_CH2_SRC, GPIO_AF_TIM1);
    GPIO_Init(PWM_RIGHT_CH2_PORT, &GPIO_InitStruct);

    // 统一的时基（左右轮同频同源）
    TIM_TimeBaseInitTypeDef TIM_BaseStruct;
    TIM_BaseStruct.TIM_Period = PWM_TIM_ARR;
    TIM_BaseStruct.TIM_Prescaler = PWM_TIM_PSC;
    TIM_BaseStruct.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_BaseStruct.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(PWM_TIM, &TIM_BaseStruct);

    TIM_OCInitTypeDef TIM_OCStruct;
    TIM_OCStruct.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCStruct.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCStruct.TIM_OCPolarity = TIM_OCPolarity_High;
    TIM_OCStruct.TIM_Pulse = 0;
    // TIM1/TIM8 为高级定时器，以下 4 个字段必须显式初始化，
    // 否则 TIM_OCxInit 会把未初始化的栈垃圾值写入 CR2/CCER，
    // 导致通道（如 CH1）输出被空闲状态配置意外关闭。
    TIM_OCStruct.TIM_OutputNState = TIM_OutputNState_Disable;  // 不使用互补输出
    TIM_OCStruct.TIM_OCNPolarity = TIM_OCNPolarity_High;
    TIM_OCStruct.TIM_OCIdleState = TIM_OCIdleState_Reset;      // 空闲输出低
    TIM_OCStruct.TIM_OCNIdleState = TIM_OCNIdleState_Reset;

    // CH1(左轮)
    TIM_OC1Init(PWM_TIM, &TIM_OCStruct);
    TIM_OC1PreloadConfig(PWM_TIM, TIM_OCPreload_Enable);
    // CH2(右轮)
    TIM_OC2Init(PWM_TIM, &TIM_OCStruct);
    TIM_OC2PreloadConfig(PWM_TIM, TIM_OCPreload_Enable);

    TIM_ARRPreloadConfig(PWM_TIM, ENABLE);
    TIM_CtrlPWMOutputs(PWM_TIM, ENABLE);   // 高级定时器主输出使能
    TIM_Cmd(PWM_TIM, ENABLE);
}

void Timer_Encoder_Init(TIM_TypeDef* TIMx, GPIO_TypeDef* GPIOx, uint16_t pin_ch1, uint16_t pin_ch2, uint8_t AF) {
    // 使能定时器时钟（编码器模式下定时器必须有时钟才能计数）
    if (TIMx == TIM2) RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    else if (TIMx == TIM3) RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    else if (TIMx == TIM4) RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
    else if (TIMx == TIM5) RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM5, ENABLE);

    if (GPIOx == GPIOA) RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    else if (GPIOx == GPIOB) RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
    else if (GPIOx == GPIOC) RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
    else if (GPIOx == GPIOD) RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);
    else if (GPIOx == GPIOE) RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);

    GPIO_InitTypeDef GPIO_InitStruct;
    GPIO_InitStruct.GPIO_Pin = pin_ch1 | pin_ch2;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStruct.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStruct.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOx, &GPIO_InitStruct);

    GPIO_PinAFConfig(GPIOx, GPIO_GetPinSource(pin_ch1), AF);
    GPIO_PinAFConfig(GPIOx, GPIO_GetPinSource(pin_ch2), AF);

    // 编码器模式。TIM2（左轮）和 TIM3（右轮）方向都反了，
    // 交换 CH1/CH2 捕获极性来反转计数方向，使电机正转时计数为正。
    if (TIMx == TIM2 || TIMx == TIM3) {
        // 左轮/右轮编码器方向反转
        TIM_EncoderInterfaceConfig(TIMx, TIM_EncoderMode_TI12,
                                   TIM_ICPolarity_Falling, TIM_ICPolarity_Rising);
    } else {
        TIM_EncoderInterfaceConfig(TIMx, TIM_EncoderMode_TI12,
                                   TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);
    }
    TIM_SetCounter(TIMx, 0);
    TIM_Cmd(TIMx, ENABLE);
}

void Timer_System_Init(void) {
    SYS_TIM_CLK_EN();

    TIM_TimeBaseInitTypeDef TIM_BaseStruct;
    TIM_BaseStruct.TIM_Period = SYS_TIM_ARR;
    TIM_BaseStruct.TIM_Prescaler = SYS_TIM_PSC;
    TIM_BaseStruct.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_BaseStruct.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(SYS_TIM, &TIM_BaseStruct);

    TIM_ITConfig(SYS_TIM, TIM_IT_Update, ENABLE);

    // 配置 NVIC 中断优先级（必须用 NVIC_Init，仅 NVIC_EnableIRQ 不会生效）
    NVIC_InitTypeDef NVIC_InitStruct;
    NVIC_InitStruct.NVIC_IRQChannel = SYS_TIM_IRQn;
    NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStruct.NVIC_IRQChannelSubPriority = 0;
    NVIC_InitStruct.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStruct);

    TIM_Cmd(SYS_TIM, ENABLE);
}
