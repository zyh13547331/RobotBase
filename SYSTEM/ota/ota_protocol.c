#include "ota_protocol.h"

#include <string.h>

// ============================================================
//  OTA 帧编解码 / 解析器（平台无关，Bootloader/App/主机参考共用）
// ============================================================

static uint16_t rd_u16_le(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t rd_u32_le(const uint8_t *p)
{
    return ((uint32_t)p[0])
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

static void wr_u16_le(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static void wr_u32_le(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

void OtaRx_Init(OtaRx_t *rx)
{
    if (rx == 0) return;
    memset(rx, 0, sizeof(*rx));
    rx->state = COMM_RX_H1;
}

static void ota_rx_abort(OtaRx_t *rx, uint8_t byte)
{
    rx->idx = 0;
    rx->state = COMM_RX_H1;
    if (byte == COMM_HEAD1) {
        rx->buf[0] = byte;
        rx->idx = 1u;
        rx->state = COMM_RX_H2;
    }
}

uint8_t OtaRx_Push(OtaRx_t *rx, uint8_t byte)
{
    if (rx == 0) return 0u;

    switch (rx->state) {
        case COMM_RX_H1:
            if (byte == COMM_HEAD1) {
                rx->buf[0] = byte;
                rx->idx = 1u;
                rx->state = COMM_RX_H2;
            }
            break;

        case COMM_RX_H2:
            if (byte == COMM_HEAD2) {
                rx->buf[1] = byte;
                rx->idx = 2u;
                rx->state = COMM_RX_LEN;
            } else {
                ota_rx_abort(rx, byte);
            }
            break;

        case COMM_RX_LEN:
            rx->buf[2] = byte;
            rx->len = byte;
            rx->idx = 3u;
            // 最小帧：4 字节头 + 1 字节 payload + 2 CRC + 1 尾 = 8
            if (rx->len < 8u || rx->len > OTA_FRAME_MAX) {
                rx->stat_len_err++;
                ota_rx_abort(rx, byte);
            } else {
                rx->state = COMM_RX_TYPE;
            }
            break;

        case COMM_RX_TYPE:
            if (byte != (uint8_t)OTA_TYPE_CTRL) {
                rx->stat_type_err++;
                ota_rx_abort(rx, byte);
            } else {
                rx->buf[3] = byte;
                rx->type = byte;
                rx->idx = 4u;
                rx->state = COMM_RX_PAYLOAD;
            }
            break;

        case COMM_RX_PAYLOAD:
            if (rx->idx >= OTA_FRAME_MAX) {
                rx->stat_overrun++;
                ota_rx_abort(rx, byte);
                break;
            }
            rx->buf[rx->idx++] = byte;
            if (rx->idx >= (uint8_t)(rx->len - 3u)) {
                rx->state = COMM_RX_CRC1;
            }
            break;

        case COMM_RX_CRC1:
            if (rx->idx >= OTA_FRAME_MAX) {
                rx->stat_overrun++;
                ota_rx_abort(rx, byte);
                break;
            }
            rx->buf[rx->idx++] = byte;
            rx->state = COMM_RX_CRC2;
            break;

        case COMM_RX_CRC2:
            if (rx->idx >= OTA_FRAME_MAX) {
                rx->stat_overrun++;
                ota_rx_abort(rx, byte);
                break;
            }
            rx->buf[rx->idx++] = byte;
            rx->state = COMM_RX_TAIL;
            break;

        case COMM_RX_TAIL:
        {
            uint16_t crc_calc;
            uint16_t crc_rx;

            if (byte != COMM_TAIL) {
                rx->stat_tail_err++;
                ota_rx_abort(rx, byte);
                break;
            }
            if (rx->idx != (uint8_t)(rx->len - 1u)) {
                rx->stat_overrun++;
                ota_rx_abort(rx, byte);
                break;
            }
            crc_calc = Crc16_CCITT(&rx->buf[2], (uint16_t)(rx->len - 5u));
            crc_rx   = rd_u16_le(&rx->buf[rx->len - 3u]);
            if (crc_calc != crc_rx) {
                rx->stat_crc_err++;
                ota_rx_abort(rx, byte);
                break;
            }
            rx->stat_ok++;
            rx->idx = 0u;
            rx->state = COMM_RX_H1;
            return 1u;
        }

        default:
            rx->state = COMM_RX_H1;
            rx->idx = 0u;
            break;
    }
    return 0u;
}

uint8_t Ota_ParseCtrl(const uint8_t *payload, uint8_t payload_len,
                      OtaCtrl_t *out)
{
    uint8_t i;

    if (out == 0) return 0u;
    memset(out, 0, sizeof(*out));
    if (payload == 0 || payload_len < 1u) return 0u;

    out->op = payload[0];
    switch (out->op) {
        case OTA_OP_ENTER:
        case OTA_OP_QUERY:
        case OTA_OP_END:
        case OTA_OP_ACTIVATE:
        case OTA_OP_ABORT:
            return (payload_len == 1u) ? 1u : 0u;

        case OTA_OP_BEGIN:
            if (payload_len != 14u) return 0u;
            out->version     = rd_u32_le(&payload[1]);
            out->size        = rd_u32_le(&payload[5]);
            out->crc32       = rd_u32_le(&payload[9]);
            out->target_slot = payload[13];
            return (out->target_slot <= OTA_SLOT_B) ? 1u : 0u;

        case OTA_OP_DATA:
            if (payload_len < 6u) return 0u;
            out->offset = rd_u32_le(&payload[1]);
            out->data_len = (uint8_t)(payload_len - 5u);
            if (out->data_len > OTA_DATA_CHUNK_MAX) return 0u;
            for (i = 0u; i < out->data_len; i++) {
                out->data[i] = payload[5u + i];
            }
            return 1u;

        default:
            // 未知 op：返回成功让上层回复 BAD_CMD
            return 1u;
    }
}

uint16_t Ota_BuildUp(uint8_t op, uint8_t status, uint32_t offset,
                     uint32_t value, uint8_t *out, uint16_t out_size)
{
    uint16_t len = 17u;
    uint16_t crc;

    if (out == 0 || out_size < len) return 0u;
    out[0] = COMM_HEAD1;
    out[1] = COMM_HEAD2;
    out[2] = (uint8_t)len;
    out[3] = (uint8_t)OTA_TYPE_UP;
    out[4] = op;
    out[5] = status;
    wr_u32_le(&out[6], offset);
    wr_u32_le(&out[10], value);
    crc = Crc16_CCITT(&out[2], (uint16_t)(len - 5u));
    wr_u16_le(&out[len - 3u], crc);
    out[len - 1u] = COMM_TAIL;
    return len;
}

uint16_t Ota_BuildCtrl(uint8_t op, const uint8_t *extra, uint8_t extra_len,
                       uint8_t *out, uint16_t out_size)
{
    uint16_t len;
    uint16_t crc;

    if (out == 0) return 0u;
    if ((uint16_t)extra_len + 8u > out_size) return 0u;
    len = (uint16_t)(extra_len + 8u);
    if (len > OTA_FRAME_MAX) return 0u;

    out[0] = COMM_HEAD1;
    out[1] = COMM_HEAD2;
    out[2] = (uint8_t)len;
    out[3] = (uint8_t)OTA_TYPE_CTRL;
    out[4] = op;
    if (extra_len > 0u && extra != 0) {
        memcpy(&out[5], extra, extra_len);
    }
    crc = Crc16_CCITT(&out[2], (uint16_t)(len - 5u));
    wr_u16_le(&out[len - 3u], crc);
    out[len - 1u] = COMM_TAIL;
    return len;
}
