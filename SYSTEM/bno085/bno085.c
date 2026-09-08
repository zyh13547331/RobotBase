#include "bno085.h"
#include <string.h>

// ---------- 硬件配置 ----------
#define BNO085_USART       UART5
#define BNO085_BAUDRATE    115200
#define BNO085_RX_PIN      GPIO_Pin_2   // PD2
#define BNO085_RX_PORT     GPIOD
#define BNO085_TX_PIN      GPIO_Pin_12  // PC12
#define BNO085_TX_PORT     GPIOC
#define BNO085_AF          GPIO_AF_UART5

// ---------- 数据包定义 ----------
// 实测真实 RVC 帧（19 字节）：AA AA + 16 字节数据 + 校验和
// 数据第 1 字节为序号(忽略)，随后 6×int16 小端 = yaw,pitch,roll(0.01°) + 加速度
// 校验和 = (AA AA 之后 16 字节之和) & 0xFF，放在末字节
#define PKT_HEAD1        0xAA
#define PKT_HEAD2        0xAA
#define RVC_FRAME_LEN    19     // 整帧长度

// ---------- 状态机 ----------
typedef enum {
    STATE_IDLE,
    STATE_GOT_HEAD1,
    STATE_GOT_HEAD2,
    STATE_GET_DATA
} ParserState_t;

static ParserState_t state = STATE_IDLE;
static uint8_t rx_buf[RVC_FRAME_LEN];
static uint8_t rx_index = 0;
static uint8_t pkt_ready = 0;
static BNO085_Data_t latest_data;

// ---------- 解析 RVC 帧（欧拉角 int16） ----------
// buf: AA AA + 16 数据 + 校验；返回 1 表示校验通过并已更新角度
static uint8_t parse_rvc_frame(uint8_t* buf, BNO085_Data_t* data) {
    uint8_t i, sum = 0;
    if (buf[0] != PKT_HEAD1 || buf[1] != PKT_HEAD2)
        return 0;
    // 校验：AA AA 之后 16 字节求和(低字节) == 末字节
    for (i = 2; i < RVC_FRAME_LEN - 1; i++) sum += buf[i];
    if (sum != buf[RVC_FRAME_LEN - 1])
        return 0;

    // 6×int16 小端，从帧偏移 3 开始（偏移 2 为序号）；yaw/pitch/roll 单位 0.01°
    int16_t yaw16 = (int16_t)(buf[3] | (buf[4] << 8));
    int16_t pit16 = (int16_t)(buf[5] | (buf[6] << 8));
    int16_t rol16 = (int16_t)(buf[7] | (buf[8] << 8));

    data->yaw   = (float)yaw16 * 0.01f;
    data->pitch = (float)pit16 * 0.01f;
    data->roll  = (float)rol16 * 0.01f;
    data->qx = data->qy = data->qz = 0.0f;   // RVC 帧不提供四元数
    data->qw = 1.0f;
    data->data_ready = 1;
    return 1;
}

// ---------- 串口初始化 ----------
static void USART5_Init(void) {
    // 使能时钟
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART5, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);

    // 配置 TX (PC12) 复用推挽
    GPIO_InitTypeDef GPIO_InitStruct;
    GPIO_InitStruct.GPIO_Pin = BNO085_TX_PIN;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStruct.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStruct.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_PinAFConfig(BNO085_TX_PORT, GPIO_PinSource12, BNO085_AF);
    GPIO_Init(BNO085_TX_PORT, &GPIO_InitStruct);

    // 配置 RX (PD2) 复用推挽输入
    GPIO_InitStruct.GPIO_Pin = BNO085_RX_PIN;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStruct.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStruct.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_PinAFConfig(BNO085_RX_PORT, GPIO_PinSource2, BNO085_AF);
    GPIO_Init(BNO085_RX_PORT, &GPIO_InitStruct);

    // 配置 USART5 参数
    USART_InitTypeDef USART_InitStruct;
    USART_InitStruct.USART_BaudRate = BNO085_BAUDRATE;
    USART_InitStruct.USART_WordLength = USART_WordLength_8b;
    USART_InitStruct.USART_StopBits = USART_StopBits_1;
    USART_InitStruct.USART_Parity = USART_Parity_No;
    USART_InitStruct.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStruct.USART_Mode = USART_Mode_Rx | USART_Mode_Tx; // 这里仅接收即可，但为了完整保留
    USART_Init(BNO085_USART, &USART_InitStruct);

    // 使能接收中断
    USART_ITConfig(BNO085_USART, USART_IT_RXNE, ENABLE);

    // 配置 NVIC
    NVIC_InitTypeDef NVIC_InitStruct;
    NVIC_InitStruct.NVIC_IRQChannel = UART5_IRQn;
    NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStruct.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStruct.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStruct);

    // 使能 USART
    USART_Cmd(BNO085_USART, ENABLE);
}

// ---------- 公共函数 ----------
void BNO085_Init(void) {
    USART5_Init();
    state = STATE_IDLE;
    rx_index = 0;
    pkt_ready = 0;
    memset(&latest_data, 0, sizeof(BNO085_Data_t));
}

// 在串口中断中调用此函数处理接收到的字节
void BNO085_ProcessByte(uint8_t byte) {
    switch (state) {
        case STATE_IDLE:
            if (byte == PKT_HEAD1) state = STATE_GOT_HEAD1;
            break;
        case STATE_GOT_HEAD1:
            if (byte == PKT_HEAD2) {
                state = STATE_GET_DATA;
                rx_index = 2;
                rx_buf[0] = PKT_HEAD1;
                rx_buf[1] = PKT_HEAD2;
            } else {
                state = STATE_IDLE;
            }
            break;
        case STATE_GET_DATA:
            if (rx_index < RVC_FRAME_LEN)
                rx_buf[rx_index++] = byte;
            if (rx_index >= RVC_FRAME_LEN) {
                // 收满一帧：校验并解析
                if (parse_rvc_frame(rx_buf, &latest_data))
                    pkt_ready = 1;
                state = STATE_IDLE;
            }
            break;
        default:
            state = STATE_IDLE;
            break;
    }
}

// 中断服务函数已迁移到 USER/stm32f4xx_it.c，由那里统一分发到 BNO085_ProcessByte()

// ---------- 获取数据 ----------
uint8_t BNO085_GetData(BNO085_Data_t* data) {
    if (pkt_ready) {
        memcpy(data, &latest_data, sizeof(BNO085_Data_t));
        pkt_ready = 0;
        latest_data.data_ready = 0;
        return 1;
    }
    return 0;
}

// 更新（如果使用轮询方式可忽略，但保留）
void BNO085_Update(void) {
    // 本驱动使用中断，不需要轮询
}
