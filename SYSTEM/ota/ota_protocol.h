#ifndef __OTA_PROTOCOL_H
#define __OTA_PROTOCOL_H

#include <stdint.h>
#include "comm_protocol.h"
#include "ota_meta.h"

// ============================================================
//  X5 <-> GD32 固件 OTA 协议（复用 AA55 帧包络）
//
//  帧格式与 comm_protocol.h 相同：
//    AA 55 | len | type | payload... | crc16(LE) | BB
//    type 0x10 = OTA_CTRL (X5 -> GD32)
//    type 0x12 = OTA_UP   (GD32 -> X5, 17 字节固定)
//
//  OTA_CTRL payload:
//    [0] op
//    QUERY/ENTER/END/ACTIVATE/ABORT : payload_len = 1
//    BEGIN  : op + version(u32) + size(u32) + crc32(u32) + target_slot(u8)
//    DATA   : op + offset(u32) + data[1..128]
//
//  OTA_UP payload (10 字节):
//    [0] op, [1] status, [2..5] offset(u32), [6..9] value(u32)
// ============================================================

#define OTA_TYPE_CTRL             0x10u
#define OTA_TYPE_UP               0x12u
#define OTA_FRAME_MAX             255u
#define OTA_DATA_CHUNK_MAX        128u

#define OTA_OP_ENTER              0x01u
#define OTA_OP_QUERY              0x02u
#define OTA_OP_BEGIN              0x03u
#define OTA_OP_DATA               0x04u
#define OTA_OP_END                0x05u
#define OTA_OP_ACTIVATE           0x06u
#define OTA_OP_ABORT              0x07u

#define OTA_STATUS_OK             0x00u
#define OTA_STATUS_BAD_CMD        0x01u
#define OTA_STATUS_BAD_ARG        0x02u
#define OTA_STATUS_FLASH_ERR      0x03u
#define OTA_STATUS_CRC_ERR        0x04u
#define OTA_STATUS_NO_SESSION     0x05u
#define OTA_STATUS_BAD_OFFSET     0x06u
#define OTA_STATUS_TOO_LARGE      0x07u
#define OTA_STATUS_BUSY           0x08u

typedef struct {
    uint8_t  op;
    uint8_t  target_slot;
    uint32_t version;
    uint32_t size;
    uint32_t crc32;
    uint32_t offset;
    uint8_t  data_len;
    uint8_t  data[OTA_DATA_CHUNK_MAX];
} OtaCtrl_t;

// ---- 增量帧解析器（独立于赛车下行 19 字节协议）----
typedef struct {
    uint8_t  state;
    uint8_t  idx;
    uint8_t  len;
    uint8_t  type;
    uint8_t  buf[OTA_FRAME_MAX];
    uint32_t stat_ok;
    uint32_t stat_crc_err;
    uint32_t stat_len_err;
    uint32_t stat_type_err;
    uint32_t stat_tail_err;
    uint32_t stat_overrun;
} OtaRx_t;

void    OtaRx_Init(OtaRx_t *rx);
// 喂入一个字节；返回 1 表示收到一帧 CRC/帧尾均合法的 OTA_CTRL 帧，
// 结果在 rx->buf / rx->len / rx->type 中。payload 起点 = buf + 4。
uint8_t OtaRx_Push(OtaRx_t *rx, uint8_t byte);

// 解析 OTA_CTRL payload；返回 1 成功（op 未知也返回 1，交给上层回 BAD_CMD）
uint8_t Ota_ParseCtrl(const uint8_t *payload, uint8_t payload_len,
                      OtaCtrl_t *out);

// 构造 OTA_UP 帧；返回帧长度（17），失败返回 0
uint16_t Ota_BuildUp(uint8_t op, uint8_t status, uint32_t offset,
                     uint32_t value, uint8_t *out, uint16_t out_size);

// 构造 OTA_CTRL 帧（给固件自检/主机参考实现用）
uint16_t Ota_BuildCtrl(uint8_t op, const uint8_t *extra, uint8_t extra_len,
                       uint8_t *out, uint16_t out_size);

#endif /* __OTA_PROTOCOL_H */
