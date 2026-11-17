#include "comm_protocol.h"

// ============================================================
//  协议层实现：CRC-16/CCITT-FALSE + 小端字节序 + 解析状态机
//  这里刻意不依赖任何 STM32 头文件，便于：
//    1) 在同一套源码上做主机侧自测（协议一致性）
//    2) 避免"上位机脚本与固件对字段理解不一致"
// ============================================================

// ---------------- 小端读写 ----------------
static void wr_u16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static uint16_t rd_u16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void wr_u32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static uint32_t rd_u32(const uint8_t *p) {
    return ((uint32_t)p[0])
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

static void wr_float(uint8_t *p, float f) {
    union { float f; uint32_t u; } cvt;
    cvt.f = f;
    wr_u32(p, cvt.u);
}

// ---------------- CRC-16/CCITT-FALSE ----------------
uint16_t Crc16_CCITT(const uint8_t *data, uint16_t len) {
    uint16_t crc = 0xFFFFu;
    uint16_t i;
    uint8_t  b;

    if (data == 0) return 0u;

    for (i = 0; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (b = 0; b < 8u; b++) {
            if ((crc & 0x8000u) != 0u) {
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

// ---------------- 上行帧编码 ----------------
uint16_t Comm_EncodeUp(const Comm_UpPayload_t *p, uint8_t *out, uint16_t out_size) {
    uint16_t crc;

    if (p == 0 || out == 0 || out_size < COMM_UP_LEN) return 0u;

    out[0] = COMM_HEAD1;
    out[1] = COMM_HEAD2;
    out[2] = (uint8_t)COMM_UP_LEN;
    out[3] = (uint8_t)COMM_TYPE_UP;

    wr_u16(&out[4],  p->seq);
    wr_u32(&out[6],  p->t_ms);
    out[10] = p->state;
    out[11] = p->flags;
    wr_u32(&out[12], (uint32_t)p->speed_left);
    wr_u32(&out[16], (uint32_t)p->speed_right);
    wr_u16(&out[20], (uint16_t)p->yaw);
    wr_u16(&out[22], (uint16_t)p->pitch);
    wr_u16(&out[24], (uint16_t)p->roll);
    wr_u16(&out[26], p->us_left);
    wr_u16(&out[28], p->us_center);
    wr_u16(&out[30], p->us_right);
    out[32] = p->us_age;
    out[33] = p->gps_fix;
    out[34] = p->gps_sat;
    wr_float(&out[35], p->longitude);
    wr_float(&out[39], p->latitude);
    wr_float(&out[43], p->altitude);
    out[47] = p->fault_code;
    out[48] = p->reset_reason;
    out[49] = p->imu_age;
    wr_u16(&out[50], p->rx_err_cnt);
    wr_u16(&out[52], p->tx_drop_cnt);
    wr_u16(&out[54], p->batt_mv);
    out[56] = p->batt_pct;

    // CRC 覆盖 frame[2 .. len-4]
    crc = Crc16_CCITT(&out[2], (uint16_t)(COMM_UP_LEN - 5u));
    wr_u16(&out[COMM_UP_LEN - 3u], crc);
    out[COMM_UP_LEN - 1u] = COMM_TAIL;

    return (uint16_t)COMM_UP_LEN;
}

// ---------------- 下行帧编码（给上位机提供参考实现）----------------
uint16_t Comm_EncodeDown(const Comm_DownCmd_t *c, uint8_t *out, uint16_t out_size) {
    uint16_t crc;

    if (c == 0 || out == 0 || out_size < COMM_DOWN_LEN) return 0u;

    out[0] = COMM_HEAD1;
    out[1] = COMM_HEAD2;
    out[2] = (uint8_t)COMM_DOWN_LEN;
    out[3] = (uint8_t)COMM_TYPE_DOWN;

    wr_u16(&out[4], c->seq);
    out[6] = c->flags;
    out[7] = c->ttl_10ms;
    wr_u32(&out[8],  (uint32_t)c->target_left);
    wr_u32(&out[12], (uint32_t)c->target_right);

    crc = Crc16_CCITT(&out[2], (uint16_t)(COMM_DOWN_LEN - 5u));
    wr_u16(&out[COMM_DOWN_LEN - 3u], crc);
    out[COMM_DOWN_LEN - 1u] = COMM_TAIL;

    return (uint16_t)COMM_DOWN_LEN;
}

// ---------------- 解析状态机 ----------------
void CommRx_Init(CommRx_t *rx) {
    uint8_t i;
    if (rx == 0) return;

    rx->state = COMM_RX_H1;
    rx->idx   = 0;
    rx->len   = 0;
    for (i = 0; i < COMM_DOWN_LEN; i++) rx->buf[i] = 0;

    rx->stat_ok       = 0;
    rx->stat_crc_err  = 0;
    rx->stat_len_err  = 0;
    rx->stat_type_err = 0;
    rx->stat_tail_err = 0;
    rx->stat_timeout  = 0;
    rx->stat_overrun  = 0;
}

uint8_t CommRx_IsMidFrame(const CommRx_t *rx) {
    return (rx != 0 && rx->state != COMM_RX_H1) ? 1u : 0u;
}

void CommRx_Timeout(CommRx_t *rx) {
    if (rx == 0) return;
    if (rx->state != COMM_RX_H1) {
        rx->stat_timeout++;
        rx->state = COMM_RX_H1;
        rx->idx   = 0;
    }
}

// 丢弃当前半帧；若本字节可能就是新帧头(AA)则顺带吃掉，避免丢掉紧跟的帧
static void rx_abort(CommRx_t *rx, uint8_t byte) {
    rx->idx   = 0;
    rx->state = COMM_RX_H1;
    if (byte == COMM_HEAD1) {
        rx->buf[0] = byte;
        rx->idx    = 1;
        rx->state  = COMM_RX_H2;
    }
}

uint8_t CommRx_Push(CommRx_t *rx, uint8_t byte, Comm_DownCmd_t *out) {
    if (rx == 0) return 0u;

    switch (rx->state) {
        case COMM_RX_H1:
            if (byte == COMM_HEAD1) {
                rx->buf[0] = byte;
                rx->idx    = 1;
                rx->state  = COMM_RX_H2;
            }
            break;

        case COMM_RX_H2:
            if (byte == COMM_HEAD2) {
                rx->buf[1] = byte;
                rx->idx    = 2;
                rx->state  = COMM_RX_LEN;
            } else if (byte == COMM_HEAD1) {
                rx->buf[0] = byte;          // AA AA... 保持对齐
                rx->idx    = 1;
            } else {
                rx->state = COMM_RX_H1;
            }
            break;

        case COMM_RX_LEN:
            rx->len = byte;
            if (rx->len != (uint8_t)COMM_DOWN_LEN) {
                rx->stat_len_err++;
                rx_abort(rx, byte);
            } else {
                rx->buf[rx->idx++] = byte;
                rx->state = COMM_RX_TYPE;
            }
            break;

        case COMM_RX_TYPE:
            if (byte != (uint8_t)COMM_TYPE_DOWN) {
                rx->stat_type_err++;
                rx_abort(rx, byte);
            } else {
                rx->buf[rx->idx++] = byte;
                rx->state = COMM_RX_PAYLOAD;
            }
            break;

        case COMM_RX_PAYLOAD:
            if (rx->idx >= (uint8_t)COMM_DOWN_LEN) {   // 防御：越界即丢弃
                rx->stat_overrun++;
                rx_abort(rx, byte);
                break;
            }
            rx->buf[rx->idx++] = byte;
            if (rx->idx >= (uint8_t)(rx->len - 3u)) {  // 已收完 payload
                rx->state = COMM_RX_CRC1;
            }
            break;

        case COMM_RX_CRC1:
            if (rx->idx >= (uint8_t)COMM_DOWN_LEN) {
                rx->stat_overrun++;
                rx_abort(rx, byte);
                break;
            }
            rx->buf[rx->idx++] = byte;
            rx->state = COMM_RX_CRC2;
            break;

        case COMM_RX_CRC2:
            if (rx->idx >= (uint8_t)COMM_DOWN_LEN) {
                rx->stat_overrun++;
                rx_abort(rx, byte);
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
                rx_abort(rx, byte);
                break;
            }
            if (rx->idx != (uint8_t)(COMM_DOWN_LEN - 1u)) {
                rx->stat_overrun++;
                rx_abort(rx, byte);
                break;
            }

            crc_calc = Crc16_CCITT(&rx->buf[2], (uint16_t)(COMM_DOWN_LEN - 5u));
            crc_rx   = rd_u16(&rx->buf[COMM_DOWN_LEN - 3u]);

            if (crc_calc != crc_rx) {
                rx->stat_crc_err++;
                rx_abort(rx, byte);
                break;
            }

            if (out != 0) {
                out->seq          = rd_u16(&rx->buf[4]);
                out->flags        = rx->buf[6];
                out->ttl_10ms     = rx->buf[7];
                out->target_left  = (int32_t)rd_u32(&rx->buf[8]);
                out->target_right = (int32_t)rd_u32(&rx->buf[12]);
            }
            rx->stat_ok++;
            rx->idx   = 0;
            rx->state = COMM_RX_H1;
            return 1u;
        }

        default:
            rx->idx   = 0;
            rx->state = COMM_RX_H1;
            break;
    }

    return 0u;
}

// 按有符号 16 位回绕语义比较：seq 是否比 last 更新
uint8_t CommSeq_IsNewer(uint16_t last, uint16_t seq) {
    return ((int16_t)(seq - last) > 0) ? 1u : 0u;
}

// ============================================================
//  固件自检
//  用与主机侧相同的黄金向量在目标板上验证 C 侧的字段偏移/字节序/CRC，
//  并注入单比特翻转、半帧、噪声三类故障模式，确认错误会被拒收。
// ============================================================

// 黄金向量（由 TOOLS/x5_protocol.py 生成，见 TOOLS/test_rdk_x5_protocol.py）
static const uint8_t s_up_golden[COMM_UP_LEN] = {
    0xAAu, 0x55u, 0x3Cu, 0x01u, 0x01u, 0x00u, 0xE8u, 0x03u, 0x00u, 0x00u, 0x02u, 0x03u,
    0x64u, 0x00u, 0x00u, 0x00u, 0x9Cu, 0xFFu, 0xFFu, 0xFFu, 0x7Bu, 0x00u, 0x38u, 0xFEu,
    0x15u, 0x03u, 0x0Au, 0x00u, 0x14u, 0x00u, 0xFFu, 0xFFu, 0x03u, 0x01u, 0x09u, 0x00u,
    0x00u, 0xE3u, 0x42u, 0x00u, 0x00u, 0xBAu, 0x41u, 0x00u, 0x00u, 0x48u, 0x41u, 0x00u,
    0x01u, 0x02u, 0x00u, 0x00u, 0x00u, 0x00u, 0xE0u, 0x2Eu, 0x4Bu, 0x65u, 0xADu, 0xBBu
};

static const uint8_t s_down_golden[COMM_DOWN_LEN] = {
    0xAAu, 0x55u, 0x13u, 0x02u, 0x07u, 0x00u, 0x01u, 0x14u, 0xFAu, 0x00u, 0x00u, 0x00u,
    0x06u, 0xFFu, 0xFFu, 0xFFu, 0xE3u, 0xE9u, 0xBBu
};

uint8_t Comm_SelfTest(void) {
    Comm_UpPayload_t up;
    Comm_DownCmd_t   dn;
    CommRx_t         rx;
    uint8_t          frame[COMM_UP_LEN];
    uint8_t          bad[COMM_DOWN_LEN];
    static const uint8_t crc_vec[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    static const uint8_t noise[] = {0x00u, 0xAAu, 0x41u, 0x55u, 0xAAu, 0x55u, 0x13u, 0x99u, 0xFFu};
    uint16_t i;
    uint8_t  got;
    uint8_t  fail = 0u;

    // ---- 1) CRC 标准向量：CRC-16/CCITT-FALSE("123456789") = 0x29B1 ----
    if (Crc16_CCITT(crc_vec, 9u) != 0x29B1u) {
        fail |= COMM_ST_CRC_VECTOR;
    }

    // ---- 2) 上行整帧编码（含 CRC 与帧尾）----
    up.seq          = 1u;
    up.t_ms         = 1000u;
    up.state        = 2u;
    up.flags        = 0x03u;
    up.speed_left   = 100;
    up.speed_right  = -100;
    up.yaw          = 123;
    up.pitch        = -456;
    up.roll         = 789;
    up.us_left      = 10u;
    up.us_center    = 20u;
    up.us_right     = 0xFFFFu;
    up.us_age       = 3u;
    up.gps_fix      = 1u;
    up.gps_sat      = 9u;
    up.longitude    = 113.5f;
    up.latitude     = 23.25f;
    up.altitude     = 12.5f;
    up.fault_code   = 0u;
    up.reset_reason = 1u;
    up.imu_age      = 2u;
    up.rx_err_cnt   = 0u;
    up.tx_drop_cnt  = 0u;
    up.batt_mv      = 12000u;
    up.batt_pct     = 75u;

    if (Comm_EncodeUp(&up, frame, (uint16_t)sizeof(frame)) != (uint16_t)COMM_UP_LEN) {
        fail |= COMM_ST_UP_GOLDEN;
    } else {
        for (i = 0; i < (uint16_t)COMM_UP_LEN; i++) {
            if (frame[i] != s_up_golden[i]) {
                fail |= COMM_ST_UP_GOLDEN;
                break;
            }
        }
    }

    // ---- 3) 下行整帧编码 ----
    dn.seq          = 7u;
    dn.flags        = COMM_FLAG_ENABLE;
    dn.ttl_10ms     = 20u;
    dn.target_left  = 250;
    dn.target_right = -250;

    if (Comm_EncodeDown(&dn, frame, (uint16_t)sizeof(frame)) != (uint16_t)COMM_DOWN_LEN) {
        fail |= COMM_ST_DOWN_GOLDEN;
    } else {
        for (i = 0; i < (uint16_t)COMM_DOWN_LEN; i++) {
            if (frame[i] != s_down_golden[i]) {
                fail |= COMM_ST_DOWN_GOLDEN;
                break;
            }
        }
    }

    // ---- 4) 解析合法帧：字段必须逐个正确 ----
    CommRx_Init(&rx);
    got = 0u;
    for (i = 0; i < (uint16_t)COMM_DOWN_LEN; i++) {
        got = CommRx_Push(&rx, s_down_golden[i], &dn);
    }
    if (got == 0u ||
        dn.seq != 7u || dn.flags != COMM_FLAG_ENABLE || dn.ttl_10ms != 20u ||
        dn.target_left != 250 || dn.target_right != -250) {
        fail |= COMM_ST_PARSE_OK;
    }

    // ---- 5) 单比特翻转必须被 CRC 拒收 ----
    for (i = 0; i < (uint16_t)COMM_DOWN_LEN; i++) bad[i] = s_down_golden[i];
    bad[8] ^= 0x01u;                    // target_left 最低位翻转
    CommRx_Init(&rx);
    got = 0u;
    for (i = 0; i < (uint16_t)COMM_DOWN_LEN; i++) {
        got = CommRx_Push(&rx, bad[i], &dn);
    }
    if (got != 0u) {
        fail |= COMM_ST_PARSE_CRC;
    }

    // ---- 6) 半帧不得被当成完整帧 ----
    CommRx_Init(&rx);
    got = 0u;
    for (i = 0; i < 10u; i++) {
        got = CommRx_Push(&rx, s_down_golden[i], &dn);
    }
    if (got != 0u || CommRx_IsMidFrame(&rx) == 0u) {
        fail |= COMM_ST_PARSE_HALF;
    }

    // ---- 7) 噪声中重新同步：噪声后紧跟合法帧必须能解出 ----
    CommRx_Init(&rx);
    got = 0u;
    for (i = 0; i < (uint16_t)sizeof(noise); i++) {
        (void)CommRx_Push(&rx, noise[i], &dn);
    }
    for (i = 0; i < (uint16_t)COMM_DOWN_LEN; i++) {
        if (CommRx_Push(&rx, s_down_golden[i], &dn) != 0u) got = 1u;
    }
    if (got == 0u) {
        fail |= COMM_ST_PARSE_RESYNC;
    }

    // ---- 8) 丢字节：允许丢帧，绝不允许永久失步 ----
    // 连发 6 帧、第 2 帧少一个字节；实测应恢复 5 帧（判据取 >=4 留余量）
    {
        uint8_t  ok_cnt = 0u;
        uint8_t  fr;
        CommRx_Init(&rx);
        for (fr = 0u; fr < 6u; fr++) {
            for (i = 0; i < (uint16_t)COMM_DOWN_LEN; i++) {
                if (fr == 1u && i == 5u) continue;      // 模拟这一帧丢一个字节
                if (CommRx_Push(&rx, s_down_golden[i], &dn) != 0u) ok_cnt++;
            }
        }
        if (ok_cnt < 4u) {
            fail |= COMM_ST_PARSE_BYTELOSS;
        }
    }

    return fail;
}
