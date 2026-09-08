#include "ultrasonic.h"
#include <string.h>

// 内部结构体：每个模块的状态
typedef struct {
    USART_TypeDef* usart;       // 串口号
    uint8_t rx_buffer[8];       // 接收缓存
    uint8_t rx_index;           // 当前接收位置
    uint16_t distance_mm;       // 最新有效距离
    uint8_t data_ready;         // 1=已收到有效数据
} Ultrasonic_Handle_t;

static Ultrasonic_Handle_t us_handles[3];
static uint8_t us_initialized = 0;

// 内部函数：串口初始化（通用）
static void USART_Ultrasonic_Init(USART_TypeDef* USARTx, uint32_t baudrate, uint8_t irqn) {
    // 使能串口时钟（所有都在 APB1 总线上）
    if (USARTx == USART2) {
        RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
        RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
        GPIO_PinAFConfig(GPIOA, GPIO_PinSource3, GPIO_AF_USART2); // PA3 作为 RX
    } else if (USARTx == USART3) {
        RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);
        RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
        GPIO_PinAFConfig(GPIOB, GPIO_PinSource11, GPIO_AF_USART3); // PB11 作为 RX
    } else if (USARTx == UART4) {
        RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART4, ENABLE);
        RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
        GPIO_PinAFConfig(GPIOC, GPIO_PinSource11, GPIO_AF_UART4);  // PC11 作为 RX
    }

    // 配置 RX 引脚为复用推挽输入（上拉）
    GPIO_InitTypeDef GPIO_InitStruct;
    GPIO_InitStruct.GPIO_Pin = (USARTx == USART2) ? GPIO_Pin_3 :
                               (USARTx == USART3) ? GPIO_Pin_11 : GPIO_Pin_11;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStruct.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStruct.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init((USARTx == USART2) ? GPIOA : (USARTx == USART3) ? GPIOB : GPIOC, &GPIO_InitStruct);

    // 配置 USART 参数
    USART_InitTypeDef USART_InitStruct;
    USART_InitStruct.USART_BaudRate = baudrate;
    USART_InitStruct.USART_WordLength = USART_WordLength_8b;
    USART_InitStruct.USART_StopBits = USART_StopBits_1;
    USART_InitStruct.USART_Parity = USART_Parity_No;
    USART_InitStruct.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStruct.USART_Mode = USART_Mode_Rx;  // 仅接收
    USART_Init(USARTx, &USART_InitStruct);

    // 使能接收中断
    USART_ITConfig(USARTx, USART_IT_RXNE, ENABLE);

    // 配置 NVIC
    NVIC_InitTypeDef NVIC_InitStruct;
    NVIC_InitStruct.NVIC_IRQChannel = irqn;
    NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStruct.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStruct.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStruct);

    // 使能串口
    USART_Cmd(USARTx, ENABLE);
}

// 解析数据包（IOE-SR05 串口输出格式：0xFF 距离高 距离低 ...，共 4 字节）
// 实际帧示例：FF 00 33 32  →  距离 = 0x0033 = 51mm
// 返回距离值（mm），若格式错误返回0xFFFF
static uint16_t Parse_SR05_Packet(uint8_t* buffer) {
    // 帧头必须是 0xFF
    if (buffer[0] != 0xFF) return 0xFFFF;
    // 距离 = (buffer[1] << 8) | buffer[2]，单位 mm
    uint16_t dist = (uint16_t)((buffer[1] << 8) | buffer[2]);
    return dist;
}

// 外部接口实现

void Ultrasonic_Init(void) {
    if (us_initialized) return;

    // 重置句柄
    for (int i = 0; i < 3; i++) {
        memset(&us_handles[i], 0, sizeof(Ultrasonic_Handle_t));
        us_handles[i].distance_mm = 0xFFFF;
    }

    // 初始化三个串口
    USART_Ultrasonic_Init(ULTRASONIC_LEFT_USART, 9600, USART2_IRQn);
    USART_Ultrasonic_Init(ULTRASONIC_CENTER_USART, 9600, USART3_IRQn);
    USART_Ultrasonic_Init(ULTRASONIC_RIGHT_USART, 9600, UART4_IRQn);

    us_initialized = 1;
}

uint16_t Ultrasonic_GetDistance(uint8_t index) {
    if (index > 2 || !us_initialized) return 0xFFFF;
    return us_handles[index].distance_mm;
}

void Ultrasonic_ProcessByte(uint8_t index, uint8_t byte)
{
    if (index > 2 || !us_initialized)
    {
        return;
    }

    Ultrasonic_Handle_t* h = &us_handles[index];

    // 简单缓存，当收到0xFF时开始新帧，否则继续
    if (byte == 0xFF)
    {
        h->rx_index = 0;
    }

    if (h->rx_index < 4)
    {
        h->rx_buffer[h->rx_index++] = byte;

        // 如果收到4个字节，尝试解析
        if (h->rx_index == 4)
        {
            uint16_t dist = Parse_SR05_Packet(h->rx_buffer);
            if (dist != 0xFFFF)
            {
                h->distance_mm = dist;
                h->data_ready = 1;
            }
            h->rx_index = 0; // 重置，准备下一帧
        }
    }
}

// 在主循环中调用（例如每隔50ms），用于处理超时或重新触发（本模块自动接收，无需触发）
void Ultrasonic_Update(void) {
    // 本驱动不需要额外操作，数据由中断自动接收并解析
    // 但为了兼容主循环，留空
}
