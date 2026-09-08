#include "bno085.h"
#include <string.h>
#include <math.h>

// ---------- 硬件配置 ----------
#define BNO085_USART       UART5
#define BNO085_BAUDRATE    115200
#define BNO085_RX_PIN      GPIO_Pin_2   // PD2
#define BNO085_RX_PORT     GPIOD
#define BNO085_TX_PIN      GPIO_Pin_12  // PC12
#define BNO085_TX_PORT     GPIOC
#define BNO085_AF          GPIO_AF_UART5

// ---------- 数据包定义 ----------
// RVC 旋转向量数据包（20 字节）
// AA AA B5 0C F2  Q1[4]  Q2[4]  Q3[4]  CHK
#define PKT_HEAD1        0xAA
#define PKT_HEAD2        0xAA
#define PKT_TYPE         0xB5     // 旋转向量
#define PKT_LEN          0x0C     // 数据长度 12 字节

// ---------- 状态机 ----------
typedef enum {
    STATE_IDLE,
    STATE_GOT_HEAD1,
    STATE_GOT_HEAD2,
    STATE_GET_TYPE,
    STATE_GET_LEN,
    STATE_GET_DATA,
    STATE_GET_CHK
} ParserState_t;

static ParserState_t state = STATE_IDLE;
static uint8_t rx_buf[20];
static uint8_t rx_index = 0;
static uint8_t data_len = 0;
static uint8_t pkt_ready = 0;
static BNO085_Data_t latest_data;

// ---------- 四元数转欧拉角 ----------
static void quaternion_to_euler(float qx, float qy, float qz, float qw, float* roll, float* pitch, float* yaw) {
    // roll (x-axis rotation)
    float sinr_cosp = 2.0f * (qw * qx + qy * qz);
    float cosr_cosp = 1.0f - 2.0f * (qx * qx + qy * qy);
    *roll = atan2f(sinr_cosp, cosr_cosp) * 180.0f / 3.14159265f;

    // pitch (y-axis rotation)
    float sinp = 2.0f * (qw * qy - qz * qx);
    if (fabs(sinp) >= 1.0f)
        *pitch = copysignf(90.0f, sinp);
    else
        *pitch = asinf(sinp) * 180.0f / 3.14159265f;

    // yaw (z-axis rotation)
    float siny_cosp = 2.0f * (qw * qz + qx * qy);
    float cosy_cosp = 1.0f - 2.0f * (qy * qy + qz * qz);
    *yaw = atan2f(siny_cosp, cosy_cosp) * 180.0f / 3.14159265f;
}

// ---------- 解析数据包 ----------
static uint8_t parse_packet(uint8_t* buf, BNO085_Data_t* data) {
    // 检查帧头和类型
    if (buf[0] != PKT_HEAD1 || buf[1] != PKT_HEAD2 || buf[2] != PKT_TYPE)
        return 0;

    // 提取四元数（小端序，4字节float）
    // 注意：BNO085 输出的四元数是 Q1, Q2, Q3, Q4（实际顺序可能为 Q1, Q2, Q3, Q4）
    // 参考：Adafruit BNO08x RVC 格式：Q1, Q2, Q3, Q4，每个 4 字节，float
    // 使用 memcpy 以避免字节对齐问题（指针直接强转可能引发 HardFault）
    float q1, q2, q3, q4;
    memcpy(&q1, &buf[4], 4);
    memcpy(&q2, &buf[8], 4);
    memcpy(&q3, &buf[12], 4);
    memcpy(&q4, &buf[16], 4);

    // 存储四元数
    data->qx = q1;
    data->qy = q2;
    data->qz = q3;
    data->qw = q4;

    // 转换为欧拉角
    float roll, pitch, yaw;
    quaternion_to_euler(q1, q2, q3, q4, &roll, &pitch, &yaw);
    data->roll = roll;
    data->pitch = pitch;
    data->yaw = yaw;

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
            if (byte == PKT_HEAD2) state = STATE_GOT_HEAD2;
            else state = STATE_IDLE;
            break;
        case STATE_GOT_HEAD2:
            if (byte == PKT_TYPE) {
                state = STATE_GET_LEN;
                rx_index = 0;
                rx_buf[rx_index++] = PKT_HEAD1;
                rx_buf[rx_index++] = PKT_HEAD2;
                rx_buf[rx_index++] = PKT_TYPE;
            } else {
                state = STATE_IDLE;
            }
            break;
        case STATE_GET_LEN:
            data_len = byte;
            rx_buf[rx_index++] = byte;
            state = STATE_GET_DATA;
            break;
        case STATE_GET_DATA:
            rx_buf[rx_index++] = byte;
            if (rx_index >= (4 + data_len)) { // 4 头字节 + 数据长度
                state = STATE_GET_CHK;
            }
            break;
        case STATE_GET_CHK:
            // 校验和（可选，简单忽略或计算）
            rx_buf[rx_index++] = byte;
            // 解析数据包
            if (parse_packet(rx_buf, &latest_data)) {
                pkt_ready = 1;
            }
            state = STATE_IDLE;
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
