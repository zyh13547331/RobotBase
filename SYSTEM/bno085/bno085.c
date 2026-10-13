#include "bno085.h"
#include "timer_config.h"   // time_ms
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

// ---- 双缓冲发布 ----
// 写入侧（ISR）只写非活动槽，写完再翻转 s_pub_active；
// 读取侧（主循环）只读自己看到的那一个槽，因此永远不会读到撕裂的结构体。
static BNO085_Data_t      s_pub[2];
static volatile uint8_t   s_pub_active   = 0;
static volatile uint32_t  s_frame_count  = 0;   // 成功发布次数（同时充当序号）
static volatile uint32_t  s_last_tick    = 0;   // 最近发布时的系统节拍
static volatile uint32_t  s_crc_err      = 0;
static volatile uint32_t  s_resync       = 0;
static volatile uint32_t  s_zero_frames  = 0;
static uint32_t           s_zero_streak  = 0;   // 连续全零帧
static uint32_t           s_consumed_seq = 0;   // 上层已读到的序号

// 连续多少个全零帧判定为模块异常（不再发布，交给数据年龄告警）
#define BNO085_ZERO_FRAME_LIMIT  50u

// ---------- 解析 RVC 帧（欧拉角 int16） ----------
// buf: AA AA + 16 数据 + 校验；返回 1 表示校验通过并已更新角度
static uint8_t parse_rvc_frame(uint8_t* buf, BNO085_Data_t* data) {
    uint8_t i, sum = 0;
    int16_t yaw16, pit16, rol16;

    if (buf[0] != PKT_HEAD1 || buf[1] != PKT_HEAD2)
        return 0;
    // 校验：AA AA 之后 16 字节求和(低字节) == 末字节
    for (i = 2; i < RVC_FRAME_LEN - 1; i++) sum += buf[i];
    if (sum != buf[RVC_FRAME_LEN - 1]) {
        s_crc_err++;
        return 0;
    }

    // 6×int16 小端，从帧偏移 3 开始（偏移 2 为序号）；yaw/pitch/roll 单位 0.01°
    yaw16 = (int16_t)(buf[3] | (buf[4] << 8));
    pit16 = (int16_t)(buf[5] | (buf[6] << 8));
    rol16 = (int16_t)(buf[7] | (buf[8] << 8));

    data->yaw   = (float)yaw16 * 0.01f;
    data->pitch = (float)pit16 * 0.01f;
    data->roll  = (float)rol16 * 0.01f;
    data->qx = data->qy = data->qz = 0.0f;   // RVC 帧不提供四元数
    data->qw = 1.0f;
    data->data_ready = 1;

    // 全零帧：模块刚上电/未初始化时常见，连续出现则不再发布，
    // 让上层的“数据年龄”机制把它当成失效，而不是拿零姿态当真值
    if (yaw16 == 0 && pit16 == 0 && rol16 == 0) {
        s_zero_frames++;
        if (s_zero_streak < 0xFFFFFFFFu) s_zero_streak++;
        if (s_zero_streak >= BNO085_ZERO_FRAME_LIMIT) {
            return 0;
        }
    } else {
        s_zero_streak = 0;
    }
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
    // UART5 抢占优先级须高于 TIM6 控制中断(2)。
    // 115200 下 1 字节 = 86.8us，F4 USART 只有移位 + RDR 两级缓冲（约 174us）；
    // 与 TIM6 同级时，控制 ISR 运行期间到达的字节无处可取，超时即 ORE 丢字节。
    NVIC_InitTypeDef NVIC_InitStruct;
    NVIC_InitStruct.NVIC_IRQChannel = UART5_IRQn;
    NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority = 1;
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
    s_pub_active   = 0;
    s_frame_count  = 0;
    s_last_tick    = 0;
    s_crc_err      = 0;
    s_resync       = 0;
    s_zero_frames  = 0;
    s_zero_streak  = 0;
    s_consumed_seq = 0;
    memset(&s_pub[0], 0, sizeof(BNO085_Data_t));
    memset(&s_pub[1], 0, sizeof(BNO085_Data_t));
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
            } else if (byte == PKT_HEAD1) {
                state = STATE_GOT_HEAD1;      // AA AA 连发，继续保持
            } else {
                s_resync++;
                state = STATE_IDLE;
            }
            break;
        case STATE_GET_DATA:
            if (rx_index < RVC_FRAME_LEN)
                rx_buf[rx_index++] = byte;
            if (rx_index >= RVC_FRAME_LEN) {
                // 收满一帧：解析到非活动槽，成功后再翻转发布
                uint8_t nxt = (uint8_t)(s_pub_active ^ 1u);
                if (parse_rvc_frame(rx_buf, &s_pub[nxt])) {
                    s_pub_active = nxt;      // 一次性发布（字节写是原子的）
                    s_frame_count++;
                    s_last_tick = time_ms;
                } else {
                    s_resync++;
                }
                state = STATE_IDLE;
                rx_index = 0;
            }
            break;
        default:
            s_resync++;
            state = STATE_IDLE;
            break;
    }
}

// 中断服务函数已迁移到 USER/stm32f4xx_it.c，由那里统一分发到 BNO085_ProcessByte()

// ---------- 获取数据 ----------
uint8_t BNO085_GetData(BNO085_Data_t* data) {
    uint8_t idx;
    uint32_t seq;

    if (data == 0) return 0;

    seq = s_frame_count;
    if (seq == 0u || seq == s_consumed_seq) return 0;   // 没有新数据
    s_consumed_seq = seq;

    // 只读“读到的那个槽”：即使 ISR 在拷贝期间翻转了 active，
    // 它写的也是另一个槽，本次拷贝依然自洽
    idx = s_pub_active;
    memcpy(data, &s_pub[idx], sizeof(BNO085_Data_t));
    return 1;
}

uint32_t BNO085_GetLastTick(void) {
    return s_last_tick;
}

uint32_t BNO085_GetFrameCount(void) {
    return s_frame_count;
}

void BNO085_GetStats(uint32_t *crc_err, uint32_t *resync, uint32_t *zero_frames) {
    if (crc_err)     *crc_err     = s_crc_err;
    if (resync)      *resync      = s_resync;
    if (zero_frames) *zero_frames = s_zero_frames;
}

// 更新（如果使用轮询方式可忽略，但保留）
void BNO085_Update(void) {
    // 本驱动使用中断，不需要轮询
}
