#ifndef __COMM_H
#define __COMM_H

#include "stm32f4xx.h"
#include "timer_config.h"   // 轮速单位换算宏 / time_ms
#include "comm_protocol.h"  // 与平台无关的帧格式、CRC、解析状态机
#include "ota_protocol.h"   // X5<->GD32 固件 OTA 帧
#include <stdint.h>

// ============================================================
//  STM32F407 <-> RDK X5 通信（传输层）
//  物理层：USART2 (PA2=TX -> X5 RX, PA3=RX <- X5 TX), 115200 8N1
//  帧格式/字段定义见 comm_protocol.h（与平台无关，可单独做主机侧测试）
//
//  收发架构：
//    RX: DMA1_Stream5 循环模式写 512B 缓冲 + USART IDLE 中断搬运
//        -> ISR 仅把 DMA 新增区间拷进 512B 软件环（执行时间有界）
//        -> 主循环 Comm_Poll() 从软件环取字节喂协议状态机
//    TX: 256B 环形缓冲 + TXE 中断。Comm_SendUp() 先检查空间能否容下整帧，
//        不足则整帧丢弃并计数，不出现半帧入队。
// ============================================================

#define COMM_TX_RING_SIZE       256u    // 必须是 2 的幂
#define COMM_TX_RING_MASK       (COMM_TX_RING_SIZE - 1u)
#define COMM_RX_RING_SIZE       512u    // 必须是 2 的幂
#define COMM_RX_RING_MASK       (COMM_RX_RING_SIZE - 1u)
#define COMM_DMA_BUF_SIZE       512u    // DMA 循环缓冲（约 44ms @115200）

// 上行发送周期（tick）；1 = 每个控制拍（10ms）发一帧 = 100Hz
#define COMM_UP_PERIOD_TICKS    1u

// 帧间超时：半帧超过该时间未续上即丢弃，避免断线后字节被当成旧帧内容
#define COMM_RX_FRAME_TIMEOUT_TICKS   10u   // = 100ms

// 链路存活判定（仅本模块上报用；安全联锁在 chassis.c）
#define COMM_LINK_TIMEOUT_MS    500u
#define COMM_LINK_TIMEOUT_TICKS (COMM_LINK_TIMEOUT_MS / CTRL_TICK_MS)

// ===== 兼容旧宏名（单位换算真值在 timer_config.h）=====
#define COMM_WHEEL_CIRC_MM      WHEEL_CIRC_MM
#define COMM_COUNTS_TO_MMPS(c)  WHEEL_COUNTS_TO_MMPS(c)
#define COMM_MMPS_TO_COUNTS(v)  WHEEL_MMPS_TO_COUNTS(v)

// ========== 统计 ==========
typedef struct {
    uint32_t tx_frames;         // 成功整帧入队的上行帧数
    uint32_t tx_frame_drop;     // 因空间不足被整帧丢弃的上行帧数
    uint32_t rx_ok;             // 合法下行帧数
    uint32_t rx_crc_err;
    uint32_t rx_len_err;
    uint32_t rx_type_err;
    uint32_t rx_tail_err;
    uint32_t rx_timeout;        // 帧间超时丢弃的半帧数
    uint32_t rx_overrun;        // 软件接收环溢出字节数
    uint32_t rx_uart_err;       // USART 错误标志(ORE/FE/NE/PE)次数
    uint32_t rx_ring_peak;      // 软件接收环使用峰值（判断主循环是否跟得上）
} Comm_Stats_t;

// ========== 对外接口 ==========
void    Comm_Init(void);
// 主循环周期调用：抽取 DMA 数据 -> 喂协议状态机 -> 帧间超时清理。
// 建议每个主循环迭代都调用（不要只放在 100Hz 节拍里，否则解析延迟变大）。
void    Comm_Poll(void);
// 非阻塞发送上行帧：整帧原子入队；空间不足则整帧丢弃并计数
void    Comm_SendUp(Comm_UpPayload_t *data);
// 1 = 取到一帧尚未处理的下行命令（取后清标志）
uint8_t Comm_GetDown(Comm_DownCmd_t *cmd);
// 1 = 取到一帧 OTA_CTRL（App 只用 ENTER/QUERY；取后清标志）
uint8_t Comm_GetOtaCtrl(OtaCtrl_t *out);
// 发送一帧 OTA_UP 回应（走同一 TX 环，整帧原子入队）
void    Comm_SendOtaUp(uint8_t op, uint8_t status, uint32_t offset,
                       uint32_t value);
// 等待 TX 环与 USART 发送完成（进入 Bootloader 复位前必须调用）
void    Comm_WaitTxIdle(uint32_t timeout_ms);
uint8_t Comm_IsLinkAlive(void);
uint32_t Comm_GetLastDownTick(void);
void    Comm_GetStats(Comm_Stats_t *st);
// USART2 中断体：TXE 发送 + IDLE 接收搬运（由 stm32f4xx_it.c 转发）
void    Comm_IRQHandler(void);

#endif
