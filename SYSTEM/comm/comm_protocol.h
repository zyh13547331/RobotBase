#ifndef __COMM_PROTOCOL_H
#define __COMM_PROTOCOL_H

#include <stdint.h>

// ============================================================
//  STM32 <-> RDK X5 二进制协议（与平台无关，只依赖 stdint）
//
//  帧结构:  AA 55 | len | type | payload... | crc16(LE) | BB
//    len   : 整帧字节数（含帧头/CRC/帧尾）
//    crc16 : CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, 不反转, 无末异或)
//            计算范围 = frame[2 .. len-4]（即 len/type + payload）
//    多字节字段一律小端
//
//  ------------------------------------------------------------------
//  上行 0x01 (STM32 -> X5, 100Hz)：COMM_UP_LEN = 60
//   off size 字段            说明
//    4   2  seq             帧序号，每帧 +1，回绕
//    6   4  t_ms            系统运行时间(ms)，32 位
//   10   1  state           底盘状态 ChassisState_t
//   11   1  flags           状态位（见 CHASSIS_FLAG_*，与 chassis.h 一致）
//   12   4  speed_left      左轮实际轮速 mm/s (i32)
//   16   4  speed_right     右轮实际轮速 mm/s (i32)
//   20   2  yaw             偏航角 0.01° (i16)
//   22   2  pitch           俯仰角 0.01° (i16)
//   24   2  roll            横滚角 0.01° (i16)
//   26   2  us_left         左超声 cm，0xFFFF=无效/超量程 (u16)
//   28   2  us_center       中超声 cm
//   30   2  us_right        右超声 cm
//   32   1  us_age          超声数据年龄 ×10ms，0xFF=从未更新
//   33   1  gps_fix         0=无效 1=单点 2=差分
//   34   1  gps_sat         卫星数
//   35   4  longitude       经度(度) f32
//   39   4  latitude        纬度(度) f32
//   43   4  altitude        海拔(米) f32
//   47   1  fault_code      最近故障码 FaultCode_t
//   48   1  reset_reason    上次复位原因 ResetReason_t
//   49   1  imu_age         IMU 数据年龄 ×10ms，0xFF=从未更新
//   50   2  rx_err_cnt      下行解析错误计数（低16位）
//   52   2  tx_drop_cnt     上行整帧被丢弃数（低16位）
//   54   2  batt_mv         电池电压 mV (u16)，0=采样未就绪/失败
//   56   1  batt_pct        电量百分比 0~100，0xFF=未知
//   57   2  crc16
//   59   1  tail = 0xBB
//
//  ------------------------------------------------------------------
//  下行 0x02 (X5 -> STM32)：COMM_DOWN_LEN = 19
//    4   2  seq             命令序号，必须单调递增（回绕按有符号16位判断）
//    6   1  flags           bit0=使能运动 bit1=解除急停 bit2=清除故障
//    7   1  ttl_10ms        命令有效期(×10ms)，0=使用默认值；超期即视为无命令
//    8   4  target_left     左轮目标轮速 mm/s (i32)
//   12   4  target_right    右轮目标轮速 mm/s (i32)
//   16   2  crc16
//   18   1  tail = 0xBB
// ============================================================

#define COMM_HEAD1              0xAA
#define COMM_HEAD2              0x55
#define COMM_TAIL               0xBB

#define COMM_TYPE_UP            0x01
#define COMM_TYPE_DOWN          0x02

#define COMM_UP_LEN             60
#define COMM_DOWN_LEN           19

// ---- 下行命令位 ----
#define COMM_FLAG_ENABLE        0x01
#define COMM_FLAG_CLEAR_ESTOP   0x02    // 上位机确认安全后解除急停锁存
#define COMM_FLAG_CLEAR_FAULT   0x04    // 清除锁存故障（需链路有效 + 序号递增）
#define COMM_FLAG_ESTOP_LATCH   0x08    // 请求急停锁存（可持续到 CLEAR_ESTOP）

// 锁存/清除类请求位：这些是"一次性状态请求"，不是连续量。
// 传输层把同一个轮询窗口内出现过的这些位做累积，避免后到的普通帧
// 覆盖掉先到的急停/清除请求（丢一次急停锁存是不安全方向）。
// 速度目标不属于此类，仍然"最新覆盖"即可。
#define COMM_FLAG_STICKY_MASK   (COMM_FLAG_CLEAR_ESTOP | COMM_FLAG_CLEAR_FAULT | COMM_FLAG_ESTOP_LATCH)

// ---- 命令有效期（tick = 10ms）----
#define COMM_DEFAULT_CMD_TTL_TICKS  20u     // 200ms
#define COMM_MIN_CMD_TTL_TICKS      5u      // 50ms
#define COMM_MAX_CMD_TTL_TICKS      100u    // 1s

// ========== CRC ==========
uint16_t Crc16_CCITT(const uint8_t *data, uint16_t len);

// ========== 下行命令 ==========
typedef struct {
    uint16_t seq;
    uint8_t  flags;
    uint8_t  ttl_10ms;
    int32_t  target_left;       // mm/s
    int32_t  target_right;      // mm/s
} Comm_DownCmd_t;

// ========== 上行载荷 ==========
typedef struct {
    uint16_t seq;
    uint32_t t_ms;
    uint8_t  state;
    uint8_t  flags;
    int32_t  speed_left;        // mm/s
    int32_t  speed_right;       // mm/s
    int16_t  yaw;
    int16_t  pitch;
    int16_t  roll;
    uint16_t us_left;
    uint16_t us_center;
    uint16_t us_right;
    uint8_t  us_age;
    uint8_t  gps_fix;
    uint8_t  gps_sat;
    float    longitude;
    float    latitude;
    float    altitude;
    uint8_t  fault_code;
    uint8_t  reset_reason;
    uint8_t  imu_age;
    uint16_t rx_err_cnt;
    uint16_t tx_drop_cnt;
    uint16_t batt_mv;           // mV, 0 = 未就绪
    uint8_t  batt_pct;          // 0~100, 0xFF = 未知
} Comm_UpPayload_t;

// 编码（返回整帧长度；out_size 不足返回 0）。
// 目标端与主机侧自测共用同一套字节序定义，避免两边理解不一致。
uint16_t Comm_EncodeUp(const Comm_UpPayload_t *p, uint8_t *out, uint16_t out_size);
uint16_t Comm_EncodeDown(const Comm_DownCmd_t *c, uint8_t *out, uint16_t out_size);

// ========== 下行解析状态机 ==========
typedef struct {
    uint8_t  state;
    uint8_t  idx;
    uint8_t  len;
    uint8_t  buf[COMM_DOWN_LEN];
    uint32_t stat_ok;
    uint32_t stat_crc_err;
    uint32_t stat_len_err;
    uint32_t stat_type_err;
    uint32_t stat_tail_err;
    uint32_t stat_timeout;
    uint32_t stat_overrun;
} CommRx_t;

// 状态机内部状态（供调试观察）
enum {
    COMM_RX_H1 = 0,
    COMM_RX_H2,
    COMM_RX_LEN,
    COMM_RX_TYPE,
    COMM_RX_PAYLOAD,
    COMM_RX_CRC1,
    COMM_RX_CRC2,
    COMM_RX_TAIL
};

void    CommRx_Init(CommRx_t *rx);
// 喂入一个字节；返回 1 表示解析出一帧合法命令（已写入 *out）
uint8_t CommRx_Push(CommRx_t *rx, uint8_t byte, Comm_DownCmd_t *out);
// 帧间超时：丢弃半帧，避免断线后把后续字节当成旧帧内容
void    CommRx_Timeout(CommRx_t *rx);
// 当前是否处于"半帧"状态（用于判定是否需要超时清理）
uint8_t CommRx_IsMidFrame(const CommRx_t *rx);

// 序号比较：seq 是否比 last 更新（按有符号 16 位回绕语义）
uint8_t CommSeq_IsNewer(uint16_t last, uint16_t seq);

// ========== 固件自检（在目标板上直接跑，不依赖上位机）==========
// 黄金向量由 TOOLS/x5_protocol.py 生成，与主机侧测试共用同一组期望值。
// 任何一端的字段偏移/字节序/CRC 改动，都会立即在下面某一项上暴露。
// 返回值：0 = 全部通过；否则对应 bit 置位（见 COMM_ST_*）
#define COMM_ST_CRC_VECTOR   0x01u   // CRC-16/CCITT-FALSE 标准向量
#define COMM_ST_UP_GOLDEN    0x02u   // 上行整帧编码
#define COMM_ST_DOWN_GOLDEN  0x04u   // 下行整帧编码
#define COMM_ST_PARSE_OK     0x08u   // 解析器对合法帧解出正确字段
#define COMM_ST_PARSE_CRC    0x10u   // 单比特翻转必须被 CRC 拒收
#define COMM_ST_PARSE_HALF   0x20u   // 半帧不得被当成完整帧
#define COMM_ST_PARSE_RESYNC 0x40u   // 噪声中重新同步并解出紧跟的合法帧
#define COMM_ST_PARSE_BYTELOSS 0x80u // 丢字节后必须能重新同步（不得永久失步）
uint8_t Comm_SelfTest(void);

#endif
