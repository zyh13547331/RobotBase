#include "comm.h"
#include "usart.h"      // UART_ClearErrors
#include <string.h>

// OTA_CTRL 帧独立解析器（与 19B 下行命令并行喂同一字节流）
static OtaRx_t   s_ota_rx;
static OtaCtrl_t s_ota_ctrl;
static volatile uint8_t s_ota_ctrl_ready = 0u;

// ============================================================
//  USART2 传输层实现
//   收：DMA1_Stream5 循环模式 -> IDLE 中断搬运 -> 512B 软件环 -> 主循环解析
//   发：256B 环形缓冲 + TXE 中断，整帧原子提交
//  协议组帧/解析在 comm_protocol.c（平台无关）
// ============================================================

// -------- 发送环形缓冲（长度须为 2 的幂）--------
static uint8_t  s_tx_buf[COMM_TX_RING_SIZE];
static volatile uint16_t s_tx_head = 0;   // 生产者(主循环)写指针
static volatile uint16_t s_tx_tail = 0;   // 消费者(TX中断)读指针

// -------- 接收：DMA 缓冲 + 软件环 --------
static uint8_t  s_dma_buf[COMM_DMA_BUF_SIZE];
static volatile uint16_t s_dma_last_pos = 0;   // 上次已搬走的 DMA 写入位置
static volatile uint16_t s_dma_wrap = 0;         // FW-6：DMA 整圈计数（TC 中断\+\+）
static volatile uint16_t s_dma_last_wrap = 0;    // 上次搬运时的 wrap

static uint8_t  s_rx_ring[COMM_RX_RING_SIZE];
static volatile uint16_t s_rx_head = 0;   // 生产者(IDLE 中断)
static volatile uint16_t s_rx_tail = 0;   // 消费者(主循环)

// -------- 协议状态机与下行命令 --------
static CommRx_t       s_rx;
static Comm_DownCmd_t s_down;
static volatile uint8_t  s_down_ready     = 0;
// 同一轮询窗口内累积的锁存/清除请求位（见 comm_protocol.h COMM_FLAG_STICKY_MASK）
static uint8_t           s_down_sticky    = 0;
static volatile uint32_t s_last_down_tick = 0;
static volatile uint32_t s_last_byte_tick = 0;
static volatile uint32_t s_rx_ring_peak   = 0;

// -------- 统计 --------
static volatile uint32_t s_stat_tx_frames     = 0;
static volatile uint32_t s_stat_tx_frame_drop = 0;
static volatile uint32_t s_stat_rx_overrun    = 0;
static volatile uint32_t s_stat_rx_uart_err   = 0;

static uint16_t s_up_seq = 0;

// F407: USART2_RX = DMA1_Stream5 / Channel4
#define COMM_RX_DMA_STREAM   DMA1_Stream5
#define COMM_RX_DMA_CHANNEL  DMA_Channel_4

// DMA -> 软件环。调用点两处：USART2 IDLE 中断（主路径）与主循环 Comm_Poll（兜底）。
// 必须互斥：s_dma_last_pos / s_rx_head 为"单生产者"语义，若主循环搬运时被
// IDLE 中断打断，两个上下文会从同一旧位置重复搬运，并可能使 s_dma_last_pos 倒退，
// 下次算出接近整圈的长度，导致大量重复字节进入解析器。
static void comm_dma_drain_locked(void) {
    uint16_t ndtr;
    uint16_t pos;
    uint16_t count;
    uint16_t i;

    ndtr = (uint16_t)DMA_GetCurrDataCounter(COMM_RX_DMA_STREAM);
    pos  = (uint16_t)(COMM_DMA_BUF_SIZE - ndtr);
    if (pos >= (uint16_t)COMM_DMA_BUF_SIZE) pos = 0;   // 防御：异常读数

    // FW-6：用「整圈计数」区分「无新数据」与「恰好一整圈」
    // （主循环停顿 > ≈ 44ms @115200 时 NDTR 会回到同值）
    if (pos == s_dma_last_pos && s_dma_wrap == s_dma_last_wrap) return;

    if (pos == s_dma_last_pos) {
        count = (uint16_t)COMM_DMA_BUF_SIZE;   // 恰好整圈：整圈都要搬
    } else {
        count = (uint16_t)((pos + COMM_DMA_BUF_SIZE - s_dma_last_pos) % COMM_DMA_BUF_SIZE);
    }

    for (i = 0; i < count; i++) {
        uint16_t p    = (uint16_t)((s_dma_last_pos + i) % COMM_DMA_BUF_SIZE);
        uint8_t  b    = s_dma_buf[p];
        uint16_t next = (uint16_t)((s_rx_head + 1u) & COMM_RX_RING_MASK);
        if (next == s_rx_tail) {
            // 软件环满：丢弃并计数；链路超时会兜底进入安全状态
            s_stat_rx_overrun++;
            continue;
        }
        s_rx_ring[s_rx_head] = b;
        s_rx_head = next;
    }
    s_dma_last_pos  = pos;
    s_dma_last_wrap = s_dma_wrap;
}

// 互斥包装：常规仅几字节（微秒级），最坏 511 字节也在几十微秒量级，
// 远小于 10ms 控制周期。
static void comm_dma_drain(void) {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    comm_dma_drain_locked();
    if (!primask) __enable_irq();
}

// ========== USART2 初始化 ==========
void Comm_Init(void) {
    GPIO_InitTypeDef GPIO_InitStruct;
    USART_InitTypeDef USART_InitStruct;
    NVIC_InitTypeDef NVIC_InitStruct;
    DMA_InitTypeDef  DMA_InitStruct;

    // 复位链路层状态
    s_tx_head = 0;
    s_tx_tail = 0;
    s_rx_head = 0;
    s_rx_tail = 0;
    s_dma_last_pos   = 0;
    s_dma_wrap       = 0;
    s_dma_last_wrap  = 0;
    s_down_ready     = 0;
    s_down_sticky    = 0;
    s_last_down_tick = 0;
    s_last_byte_tick = 0;
    s_rx_ring_peak   = 0;
    s_up_seq         = 0;
    memset(&s_down, 0, sizeof(s_down));
    CommRx_Init(&s_rx);
    OtaRx_Init(&s_ota_rx);
    memset(&s_ota_ctrl, 0, sizeof(s_ota_ctrl));
    s_ota_ctrl_ready = 0u;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_DMA1, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

    // 复位 USART2 外设，清除 Bootloader 可能遗留的 RXNEIE/TXEIE/IDLEIE 状态
    USART_DeInit(USART2);
    NVIC_ClearPendingIRQ(USART2_IRQn);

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

    // ---- 接收：DMA 循环模式 ----
    DMA_DeInit(COMM_RX_DMA_STREAM);
    DMA_InitStruct.DMA_Channel            = COMM_RX_DMA_CHANNEL;
    DMA_InitStruct.DMA_PeripheralBaseAddr = (uint32_t)(&USART2->DR);
    DMA_InitStruct.DMA_Memory0BaseAddr    = (uint32_t)s_dma_buf;
    DMA_InitStruct.DMA_DIR                = DMA_DIR_PeripheralToMemory;
    DMA_InitStruct.DMA_BufferSize         = (uint16_t)COMM_DMA_BUF_SIZE;
    DMA_InitStruct.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    DMA_InitStruct.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    DMA_InitStruct.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    DMA_InitStruct.DMA_MemoryDataSize     = DMA_MemoryDataSize_Byte;
    DMA_InitStruct.DMA_Mode               = DMA_Mode_Circular;
    DMA_InitStruct.DMA_Priority           = DMA_Priority_High;
    DMA_InitStruct.DMA_FIFOMode           = DMA_FIFOMode_Disable;
    DMA_InitStruct.DMA_FIFOThreshold      = DMA_FIFOThreshold_HalfFull;
    DMA_InitStruct.DMA_MemoryBurst        = DMA_MemoryBurst_Single;
    DMA_InitStruct.DMA_PeripheralBurst    = DMA_PeripheralBurst_Single;
    DMA_Init(COMM_RX_DMA_STREAM, &DMA_InitStruct);
    DMA_Cmd(COMM_RX_DMA_STREAM, ENABLE);
    DMA_ITConfig(COMM_RX_DMA_STREAM, DMA_IT_TC, ENABLE);   // FW-6：整圈计数中断

    // 只开 IDLE 中断（有突发就搬运）；TXE 中断在真正有数据时才开
    USART_ITConfig(USART2, USART_IT_IDLE, ENABLE);
    USART_DMACmd(USART2, USART_DMAReq_Rx, ENABLE);

    NVIC_InitStruct.NVIC_IRQChannel                   = USART2_IRQn;
    NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStruct.NVIC_IRQChannelSubPriority        = 2;
    NVIC_InitStruct.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStruct);

    // FW-6：DMA 传输完成中断（整圈）——优先级低于串口中断
    NVIC_InitStruct.NVIC_IRQChannel                   = DMA1_Stream5_IRQn;
    NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority = 3;
    NVIC_InitStruct.NVIC_IRQChannelSubPriority        = 3;
    NVIC_InitStruct.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStruct);

    USART_Cmd(USART2, ENABLE);

    // 上电时丢弃可能已收到的垃圾字节
    s_dma_last_pos = (uint16_t)(COMM_DMA_BUF_SIZE - (uint16_t)DMA_GetCurrDataCounter(COMM_RX_DMA_STREAM));
}

// 通用整帧入队：检查空间够整帧 -> 写缓冲 -> 原子提交 head
static uint8_t comm_tx_enqueue(const uint8_t *frame, uint16_t len) {
    uint16_t free_bytes;
    uint16_t i;
    uint16_t head;

    if (frame == 0 || len == 0u) return 0u;
    free_bytes = (uint16_t)((s_tx_tail + COMM_TX_RING_SIZE - s_tx_head - 1u) & COMM_TX_RING_MASK);
    if (free_bytes < len) {
        s_stat_tx_frame_drop++;
        return 0u;
    }
    head = s_tx_head;
    for (i = 0u; i < len; i++) {
        s_tx_buf[head] = frame[i];
        head = (uint16_t)((head + 1u) & COMM_TX_RING_MASK);
    }
    s_tx_head = head;
    s_stat_tx_frames++;
    if (s_tx_tail != s_tx_head) {
        USART_ITConfig(USART2, USART_IT_TXE, ENABLE);
    }
    return 1u;
}

// ========== 发送上行帧：整帧原子入队 ==========
void Comm_SendUp(Comm_UpPayload_t *data) {
    uint8_t  frame[COMM_UP_LEN];
    uint16_t len;

    if (data == 0) return;

    // 帧序号由本模块统一维护，保证单调递增
    s_up_seq++;
    data->seq = s_up_seq;

    len = Comm_EncodeUp(data, frame, (uint16_t)sizeof(frame));
    if (len == 0u) return;
    (void)comm_tx_enqueue(frame, len);
}

void Comm_SendOtaUp(uint8_t op, uint8_t status, uint32_t offset,
                    uint32_t value) {
    uint8_t  frame[24];
    uint16_t len = Ota_BuildUp(op, status, offset, value,
                               frame, (uint16_t)sizeof(frame));
    if (len == 0u) return;
    (void)comm_tx_enqueue(frame, len);
}

void Comm_WaitTxIdle(uint32_t timeout_ms) {
    uint32_t start = time_ms;
    while (s_tx_tail != s_tx_head ||
           USART_GetFlagStatus(USART2, USART_FLAG_TC) == RESET) {
        if ((uint32_t)(time_ms - start) > timeout_ms) break;
    }
}

// ========== 主循环：抽取 + 解析 + 超时清理 ==========
void Comm_Poll(void) {
    uint32_t now = time_ms;
    uint16_t used;

    // 1) DMA -> 软件环（IDLE 中断是主路径，这里是兜底，保证主循环慢时也不丢）
    comm_dma_drain();

    // 2) 软件环 -> 协议状态机
    while (s_rx_tail != s_rx_head) {
        uint8_t b = s_rx_ring[s_rx_tail];
        s_rx_tail = (uint16_t)((s_rx_tail + 1u) & COMM_RX_RING_MASK);

        if (CommRx_Push(&s_rx, b, &s_down)) {
            s_down_ready     = 1u;
            // 累积锁存/清除请求：s_down 会被后一帧覆盖，但这些位不能丢
            s_down_sticky   |= (uint8_t)(s_down.flags & (uint8_t)COMM_FLAG_STICKY_MASK);
            s_last_down_tick = now;
        }
        if (OtaRx_Push(&s_ota_rx, b)) {
            if (s_ota_rx.len >= 8u) {
                uint8_t pay_len = (uint8_t)(s_ota_rx.len - 7u);
                OtaCtrl_t tmp;
                if (Ota_ParseCtrl(&s_ota_rx.buf[4], pay_len, &tmp)) {
                    s_ota_ctrl = tmp;
                    s_ota_ctrl_ready = 1u;
                }
            }
        }
        s_last_byte_tick = now;
    }

    // 3) 帧间超时：半帧不允许长期滞留，否则断线后新字节会被当成旧帧内容
    if (CommRx_IsMidFrame(&s_rx) &&
        ((now - s_last_byte_tick) > (uint32_t)COMM_RX_FRAME_TIMEOUT_TICKS)) {
        CommRx_Timeout(&s_rx);
    }
    if (s_ota_rx.state != COMM_RX_H1 &&
        ((now - s_last_byte_tick) > (uint32_t)COMM_RX_FRAME_TIMEOUT_TICKS)) {
        OtaRx_Init(&s_ota_rx);
    }

    // 4) 软件环使用峰值（用于判断主循环是否跟得上）
    used = (uint16_t)((s_rx_head + COMM_RX_RING_SIZE - s_rx_tail) & COMM_RX_RING_MASK);
    if (used > s_rx_ring_peak) s_rx_ring_peak = used;
}

// ========== 获取下行数据 ==========
uint8_t Comm_GetDown(Comm_DownCmd_t *cmd) {
    if (cmd == 0) return 0u;
    if (!s_down_ready) return 0u;

    *cmd = s_down;
    // 把窗口内累积过的锁存/清除请求并进来，再清累积。
    // 这样即使窗口内先到 ESTOP_LATCH、后到普通 ENABLE 帧，
    // 急停请求也不会被覆盖丢失。
    cmd->flags |= s_down_sticky;
    s_down_sticky = 0u;

    s_down_ready = 0u;
    return 1u;
}

uint8_t Comm_GetOtaCtrl(OtaCtrl_t *out) {
    if (out == 0) return 0u;
    if (!s_ota_ctrl_ready) return 0u;
    *out = s_ota_ctrl;
    s_ota_ctrl_ready = 0u;
    return 1u;
}

// ========== 链路状态与统计 ==========
uint8_t Comm_IsLinkAlive(void) {
    if (s_rx.stat_ok == 0u) return 0u;      // 从未收到过合法帧
    return ((uint32_t)(time_ms - s_last_down_tick) < (uint32_t)COMM_LINK_TIMEOUT_TICKS) ? 1u : 0u;
}

uint32_t Comm_GetLastDownTick(void) {
    return s_last_down_tick;
}

void Comm_GetStats(Comm_Stats_t *st) {
    if (st == 0) return;
    st->tx_frames     = s_stat_tx_frames;
    st->tx_frame_drop = s_stat_tx_frame_drop;
    st->rx_ok         = s_rx.stat_ok;
    st->rx_crc_err    = s_rx.stat_crc_err;
    st->rx_len_err    = s_rx.stat_len_err;
    st->rx_type_err   = s_rx.stat_type_err;
    st->rx_tail_err   = s_rx.stat_tail_err;
    st->rx_timeout    = s_rx.stat_timeout;
    st->rx_overrun    = s_stat_rx_overrun + s_rx.stat_overrun;
    st->rx_uart_err   = s_stat_rx_uart_err;
    st->rx_ring_peak  = s_rx_ring_peak;
}

// FW-6：DMA 轮询模式走完一整圈——计数供 comm_dma_drain_locked 使用
void DMA1_Stream5_IRQHandler(void)
{
    if (DMA_GetITStatus(COMM_RX_DMA_STREAM, DMA_IT_TCIF5) != RESET) {
        DMA_ClearITPendingBit(COMM_RX_DMA_STREAM, DMA_IT_TCIF5);
        s_dma_wrap++;
    }
}

// ========== USART2 中断体：TXE 发送 + IDLE 接收搬运 ==========
void Comm_IRQHandler(void) {
    // ---- 发送：寄存器空则继续喂数据；缓冲耗尽后关掉 TXE 中断 ----
    if ((USART2->CR1 & USART_CR1_TXEIE) != 0u &&
        USART_GetFlagStatus(USART2, USART_FLAG_TXE) != RESET) {
        if (s_tx_tail != s_tx_head) {
            USART_SendData(USART2, (uint16_t)s_tx_buf[s_tx_tail]);
            s_tx_tail = (uint16_t)((s_tx_tail + 1u) & COMM_TX_RING_MASK);
        } else {
            USART_ITConfig(USART2, USART_IT_TXE, DISABLE);
        }
    }

    // ---- 接收：IDLE = 一段突发结束 ----
    if (USART_GetFlagStatus(USART2, USART_FLAG_IDLE) != RESET) {
        volatile uint32_t tmp;
        // 清 IDLE 的标准序列：读 SR 再读 DR
        tmp = USART2->SR;
        tmp = USART2->DR;
        (void)tmp;
        comm_dma_drain();
    }

    // ---- 串口错误：ORE/FE/NE/PE 必须显式清除，否则会静默丢字节 ----
    UART_ClearErrors(USART2, &s_stat_rx_uart_err);
}


