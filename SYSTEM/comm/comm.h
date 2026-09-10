#ifndef __COMM_H
#define __COMM_H

#include "stm32f4xx.h"
#include "timer_config.h"   // WHEEL_DIAMETER_MM / WHEEL_COUNTS_PER_REV（mm/s 换算用）
#include <stdint.h>

// ============================================================
//  STM32F407 <-> RDK X5 二进制通信协议
//  物理层：USART2 (PA2=TX → X5 RX, PA3=RX ← X5 TX), 115200 8N1
//
//  帧结构：AA 55 | len | type | payload... | checksum | tail(BB)
//    len      = 整帧长度（含帧头/校验/帧尾）
//    checksum = frame[2 .. len-3] 逐字节累加和 & 0xFF
//    多字节字段一律【小端】(STM32 与 X5 同为 ARM 小端，直接 memcpy)
//
//  上行 0x01（STM32 → X5，100Hz）：COMM_UP_LEN = 45
//    off size field
//     4   2  seq          帧序号，每帧 +1，溢出回绕
//     6   2  t_ms         系统运行时间(ms)，16 位回绕（约 65.5s 一轮）
//     8   4  speed_left   左轮实际轮速 mm/s (i32，带符号)
//    12   4  speed_right  右轮实际轮速 mm/s (i32)
//    16   2  yaw          偏航角 0.01° (i16)
//    18   2  pitch        俯仰角 0.01° (i16)
//    20   2  roll         横滚角 0.01° (i16)
//    22   2  us_left      左超声 cm，0xFFFF=无效/超量程 (u16)
//    24   2  us_center    中超声 cm
//    26   2  us_right     右超声 cm
//    28   1  us_age       超声最近一次更新距今的 10ms 数，0xFF=从未更新
//    29   1  gps_fix      0=无效 1=单点定位 2=差分
//    30   1  gps_sat      卫星数
//    31   4  longitude    经度(度) f32
//    35   4  latitude     纬度(度) f32
//    39   4  altitude     海拔(米) f32
//    43   1  checksum     frame[2..42] 累加和
//    44   1  tail = 0xBB
//
//  下行 0x02（X5 → STM32）：COMM_DOWN_LEN = 15
//     4   1  flags        bit0=1 使能运动，0=停车（急停）
//     5   4  target_left  左轮目标轮速 mm/s (i32)
//     9   4  target_right 右轮目标轮速 mm/s (i32)
//    13   1  checksum     frame[2..12] 累加和
//    14   1  tail = 0xBB
// ============================================================

#define COMM_HEAD1      0xAA
#define COMM_HEAD2      0x55
#define COMM_TAIL       0xBB

#define COMM_TYPE_UP    0x01    // STM32 -> X5 状态帧
#define COMM_TYPE_DOWN  0x02    // X5 -> STM32 指令帧

#define COMM_UP_LEN     45      // F4 -> X5 整帧长度
#define COMM_DOWN_LEN   15      // X5 -> F4 整帧长度

// ===== 失联保护 =====
// 超过该时间没收到合法下行帧 => 判失联，速度目标强制清零（防飞车）
#define COMM_LINK_TIMEOUT_MS     500u
#define COMM_LINK_TIMEOUT_TICKS  (COMM_LINK_TIMEOUT_MS / 10u)   // time_ms 单位为 10ms

// ===== 是否由 RDK X5 下发速度目标 =====
// 1 = PID 目标来自下行帧（失联则停车）；0 = 用 timer_config.h 里的固定目标
#define COMM_USE_X5_TARGETS  1

// ===== 轮速单位换算 =====
//   rps     = counts/s ÷ WHEEL_COUNTS_PER_REV
//   mm/s    = rps × π × WHEEL_DIAMETER_MM
#define COMM_WHEEL_CIRC_MM        (3.14159265f * (float)WHEEL_DIAMETER_MM)
#define COMM_COUNTS_TO_MMPS(c)    ((float)(c) * COMM_WHEEL_CIRC_MM / (float)WHEEL_COUNTS_PER_REV)
#define COMM_MMPS_TO_COUNTS(v)    ((float)(v) * (float)WHEEL_COUNTS_PER_REV / COMM_WHEEL_CIRC_MM)

// 系统 10ms 节拍（TIM6 中断递增，永不回零），用于链路超时判定
extern volatile uint32_t time_ms;

// ========== 上行数据结构（F4 -> X5）==========
// 注意：seq 由 Comm_SendUp 内部自增填入，调用者无需关心
typedef struct {
    uint16_t seq;           // 帧序号（Comm_SendUp 内部维护）
    uint16_t t_ms;          // 系统运行时间 ms（低 16 位回绕）
    int32_t  speed_left;    // 左轮速度 mm/s
    int32_t  speed_right;   // 右轮速度 mm/s
    int16_t  yaw;           // 偏航角 0.01°
    int16_t  pitch;         // 俯仰角 0.01°
    int16_t  roll;          // 横滚角 0.01°
    uint16_t us_left;       // 左超声波 cm，0xFFFF=无效
    uint16_t us_center;     // 中超声波 cm
    uint16_t us_right;      // 右超声波 cm
    uint8_t  us_age;        // 超声数据年龄 ×10ms，0xFF=从未更新
    uint8_t  gps_fix;       // 0=无效, 1=定位, 2=差分
    uint8_t  gps_sat;       // 卫星数量
    float    longitude;     // 经度 (度)
    float    latitude;      // 纬度 (度)
    float    altitude;      // 海拔 (米)
} Comm_UpData_t;

// ========== 下行数据结构（X5 -> F4）==========
typedef struct {
    uint8_t  flags;         // bit0=1 使能运动, 0=停车
    int32_t  target_left;   // 左轮目标速度 mm/s
    int32_t  target_right;  // 右轮目标速度 mm/s
} Comm_DownData_t;

// ========== 对外接口 ==========
void    Comm_Init(void);
void    Comm_SendUp(Comm_UpData_t *data);   // 非阻塞：整帧入环形缓冲后由 TX 中断发出
uint8_t Comm_GetDown(Comm_DownData_t *data); // 1=取到一帧新的下行指令（取后清标志）
void    Comm_ParseByte(uint8_t byte);       // 下行逐字节解析（也可单独测试用）
void    Comm_IRQHandler(void);              // USART2 中断体：RXNE 收字节 + TXE 发字节
uint8_t Comm_IsLinkAlive(void);             // 1=下行链路正常（超时内收到过合法帧）
void    Comm_GetStats(uint32_t *tx_frames, uint32_t *tx_drop,
                      uint32_t *rx_ok, uint32_t *rx_err);

#endif
