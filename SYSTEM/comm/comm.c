#include "comm.h"
#include <string.h>

// ============================================================
//  STM32F407 <-> RDK X5 通信实现（USART2: PA2=TX / PA3=RX）
//   - 发送：TXE 中断 + 环形缓冲，主循环绝不阻塞
//   - 接收：逐字节状态机 + len/type/checksum/tail 校验，出错自动重同步
//   - 链路：COMM_LINK_TIMEOUT_TICKS 内无合法下行帧 -> 判失联（上层停车）
// ============================================================

// -------- 发送环形缓冲（长度须为 2 的幂）--------
#define COMM_TX_SIZE   256
static uint8_t  tx_buf[COMM_TX_SIZE];
static volatile uint16_t tx_head = 0;   // 生产者(主循环)写指针
static volatile uint16_t tx_tail = 0;   // 消费者(TX中断)读指针
static volatile uint32_t stat_tx_frames = 0;
static volatile uint32_t stat_tx_drop   = 0;

// -------- 接收状态机 --------
enum { RX_H1 = 0, RX_H2, RX_LEN, RX_TYPE, RX_PAYLOAD, RX_SUM, RX_TAIL };
static uint8_t rx_state = RX_H1;
static uint8_t rx_buf[COMM_DOWN_LEN];
static uint8_t rx_idx = 0;
static uint8_t rx_len = 0;

static Comm_DownData_t   down_data;
static volatile uint8_t  down_ready     = 0;
static volatile uint32_t last_down_tick = 0;   // 上次收到合法下行帧的系统 tick
static volatile uint32_t stat_rx_ok  = 0;
static volatile uint32_t stat_rx_err = 0;

static uint16_t up_seq = 0;

// ========== 发送：入队 ==========
static void Comm_TxPut(uint8_t b) {
    uint16_t next = (uint16_t)((tx_head + 1) & (COMM_TX_SIZE - 1));
    if (next == tx_tail) {              // 缓冲满：丢弃该字节并计数
        stat_tx_drop++;
        return;
    }
    tx_buf[tx_head] = b;
    tx_head = next;
}

// ========== 发送：启动 TXE 中断把缓冲发空 ==========
static void Comm_TxStart(void) {
    if (tx_tail != tx_head) {
        USART_ITConfig(USART2, USART_IT_TXE, ENABLE);   // ISR 发空后自关
    }
}

// ========== USART2 初始化 ==========
void Comm_Init(void) {
    GPIO_InitTypeDef GPIO_InitStruct;
    USART_InitTypeDef USART_InitStruct;
    NVIC_InitTypeDef NVIC_InitStruct;

    // 复位链路层状态
    tx_head = 0;
    tx_tail = 0;
    rx_state = RX_H1;
    rx_idx = 0;
    rx_len = 0;
    down_ready = 0;
    last_down_tick = 0;
    up_seq = 0;

    // USART2 在 APB1 总线上
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

    // PA2 (TX), PA3 (RX) 复用为 USART2
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource2, GPIO_AF_USART2);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource3, GPIO_AF_USART2);

    GPIO_InitStruct.GPIO_Pin   = GPIO_Pin_2 | GPIO_Pin_3;
    GPIO_InitStruct.GPIO_Mode  = GPIO_Mode_AF;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStruct.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStruct.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &GPIO_InitStruct);

    USART_InitStruct.USART_BaudRate            = 115200;
    USART_InitStruct.USART_WordLength          = USART_WordLength_8b;
    USART_InitStruct.USART_StopBits            = USART_StopBits_1;
    USART_InitStruct.USART_Parity              = USART_Parity_No;
    USART_InitStruct.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStruct.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART2, &USART_InitStruct);

    // 只开接收中断；发送(TXE)中断在真正有数据时才开，避免空转
    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);

    NVIC_InitStruct.NVIC_IRQChannel                   = USART2_IRQn;
    NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStruct.NVIC_IRQChannelSubPriority        = 2;
    NVIC_InitStruct.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStruct);

    USART_Cmd(USART2, ENABLE);
}

// ========== 发送上行帧（非阻塞：整帧入环形缓冲，由 TXE 中断发出）==========
void Comm_SendUp(Comm_UpData_t *data) {
    uint8_t  frame[COMM_UP_LEN];
    uint8_t  idx = 2;
    uint8_t  i;
    uint8_t  sum = 0;
    uint16_t seq;

    if (data == 0) return;

    seq = ++up_seq;         // 帧序号由本模块统一维护，保证单调递增
    data->seq = seq;

    // 帧头 + 长度 + 类型
    frame[0] = COMM_HEAD1;
    frame[1] = COMM_HEAD2;
    frame[idx++] = (uint8_t)COMM_UP_LEN;
    frame[idx++] = (uint8_t)COMM_TYPE_UP;

    // 序号 / 时间戳
    memcpy(&frame[idx], &seq,                2); idx += 2;
    memcpy(&frame[idx], &data->t_ms,         2); idx += 2;

    // 左右轮速度 (mm/s)
    memcpy(&frame[idx], &data->speed_left,   4); idx += 4;
    memcpy(&frame[idx], &data->speed_right,  4); idx += 4;

    // IMU 姿态 (0.01°)
    memcpy(&frame[idx], &data->yaw,          2); idx += 2;
    memcpy(&frame[idx], &data->pitch,        2); idx += 2;
    memcpy(&frame[idx], &data->roll,         2); idx += 2;

    // 超声波 (cm)
    memcpy(&frame[idx], &data->us_left,      2); idx += 2;
    memcpy(&frame[idx], &data->us_center,    2); idx += 2;
    memcpy(&frame[idx], &data->us_right,     2); idx += 2;
    frame[idx++] = data->us_age;

    // GPS
    frame[idx++] = data->gps_fix;
    frame[idx++] = data->gps_sat;
    memcpy(&frame[idx], &data->longitude,    4); idx += 4;
    memcpy(&frame[idx], &data->latitude,     4); idx += 4;
    memcpy(&frame[idx], &data->altitude,     4); idx += 4;

    // 校验和：frame[2 .. idx-1]（此时 idx == COMM_UP_LEN-2）
    for (i = 2; i < idx; i++) {
        sum += frame[i];
    }
    frame[idx++] = sum;             // checksum
    frame[idx++] = COMM_TAIL;       // tail

    for (i = 0; i < COMM_UP_LEN; i++) {
        Comm_TxPut(frame[i]);
    }
    stat_tx_frames++;
    Comm_TxStart();
}

// ========== 获取下行数据 ==========
uint8_t Comm_GetDown(Comm_DownData_t *data) {
    if (data == 0) return 0;
    if (!down_ready) return 0;
    memcpy(data, &down_data, sizeof(Comm_DownData_t));
    down_ready = 0;
    return 1;
}

// ========== 链路状态与统计 ==========
uint8_t Comm_IsLinkAlive(void) {
    if (stat_rx_ok == 0) return 0;      // 从未收到过合法帧
    return ((uint32_t)(time_ms - last_down_tick) < COMM_LINK_TIMEOUT_TICKS) ? 1u : 0u;
}

void Comm_GetStats(uint32_t *tx_frames, uint32_t *tx_drop,
                   uint32_t *rx_ok, uint32_t *rx_err) {
    if (tx_frames) *tx_frames = stat_tx_frames;
    if (tx_drop)   *tx_drop   = stat_tx_drop;
    if (rx_ok)     *rx_ok     = stat_rx_ok;
    if (rx_err)    *rx_err    = stat_rx_err;
}

// ========== 接收：出错重同步 ==========
// 丢弃当前帧；若本字节可能就是新帧头(AA)则顺带吃掉，避免丢掉紧跟的帧
static void Comm_RxAbort(uint8_t byte) {
    stat_rx_err++;
    rx_idx = 0;
    rx_state = RX_H1;
    if (byte == COMM_HEAD1) {
        rx_buf[0] = byte;
        rx_idx = 1;
        rx_state = RX_H2;
    }
}

// ========== 接收：逐字节状态机 ==========
void Comm_ParseByte(uint8_t byte) {
    switch (rx_state) {
        case RX_H1:                                 // 等帧头1 AA
            if (byte == COMM_HEAD1) {
                rx_buf[0] = byte;
                rx_idx = 1;
                rx_state = RX_H2;
            }
            break;

        case RX_H2:                                 // 等帧头2 55
            if (byte == COMM_HEAD2) {
                rx_buf[1] = byte;
                rx_idx = 2;
                rx_state = RX_LEN;
            } else if (byte == COMM_HEAD1) {
                rx_buf[0] = byte;                   // AA AA... 重新对齐
                rx_idx = 1;
            } else {
                rx_state = RX_H1;
            }
            break;

        case RX_LEN:                                // 长度
            rx_len = byte;
            if (rx_len != COMM_DOWN_LEN) {
                Comm_RxAbort(byte);
            } else {
                rx_buf[rx_idx++] = byte;
                rx_state = RX_TYPE;
            }
            break;

        case RX_TYPE:                               // 帧类型
            if (byte != COMM_TYPE_DOWN) {
                Comm_RxAbort(byte);
            } else {
                rx_buf[rx_idx++] = byte;
                rx_state = RX_PAYLOAD;
            }
            break;

        case RX_PAYLOAD:                            // 载荷（收到校验和前一个字节）
            rx_buf[rx_idx++] = byte;
            if (rx_idx >= (uint8_t)(rx_len - 2)) {
                rx_state = RX_SUM;
            }
            break;

        case RX_SUM:                                // 校验和
            rx_buf[rx_idx++] = byte;
            rx_state = RX_TAIL;
            break;

        case RX_TAIL:                               // 帧尾 + 校验
        {
            uint8_t sum = 0, i;
            if (byte == COMM_TAIL) {
                for (i = 2; i < (uint8_t)(rx_len - 2); i++) {
                    sum += rx_buf[i];
                }
            }
            if (byte == COMM_TAIL && sum == rx_buf[rx_len - 2]) {
                down_data.flags = rx_buf[4];
                memcpy(&down_data.target_left,  &rx_buf[5], 4);
                memcpy(&down_data.target_right, &rx_buf[9], 4);
                down_ready = 1;
                last_down_tick = time_ms;
                stat_rx_ok++;
                rx_idx = 0;
                rx_state = RX_H1;
            } else {
                Comm_RxAbort(byte);
            }
            break;
        }

        default:
            rx_idx = 0;
            rx_state = RX_H1;
            break;
    }
}

// ========== USART2 中断体（RXNE 收字节 + TXE 发字节）==========
void Comm_IRQHandler(void) {
    // ---- 发送：寄存器空则继续喂数据；缓冲耗尽后关掉 TXE 中断 ----
    if ((USART2->CR1 & USART_CR1_TXEIE) != 0 &&
        USART_GetFlagStatus(USART2, USART_FLAG_TXE) != RESET) {
        if (tx_tail != tx_head) {
            USART_SendData(USART2, tx_buf[tx_tail]);
            tx_tail = (uint16_t)((tx_tail + 1) & (COMM_TX_SIZE - 1));
        } else {
            USART_ITConfig(USART2, USART_IT_TXE, DISABLE);
        }
    }

    // ---- 接收：收到一个字节 ----
    if (USART_GetITStatus(USART2, USART_IT_RXNE) != RESET) {
        Comm_ParseByte((uint8_t)USART_ReceiveData(USART2));
    }
}

