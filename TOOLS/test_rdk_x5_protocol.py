#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
协议一致性与异常行为测试（离线，不需要硬件）

运行:
    python TOOLS/test_rdk_x5_protocol.py -v

覆盖内容（对应"建议实施顺序"第 8 步）:
    * CRC 标准向量
    * 上行/下行黄金向量（并与固件 comm_protocol.c 里的黄金表逐字节比对）
    * 合法帧、连续帧、丢字节、插噪声、半帧、错校验、错长度、错类型、错帧尾
    * 解析器出错后重新同步（不能因为一次错误就丢掉紧跟的合法帧）
    * 命令序号单调性（含 16 位回绕）
    * C 头文件常量与 Python 侧常量的一致性（防止两边定义漂移）

不覆盖（必须上硬件）:
    缓冲区满、UART 电气层错误、实际超时停车 —— 见 TOOLS/fault_inject.py
"""

import os
import re
import struct
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import x5_protocol as P  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
COMM_PROTOCOL_H = os.path.join(ROOT, "SYSTEM", "comm", "comm_protocol.h")
COMM_PROTOCOL_C = os.path.join(ROOT, "SYSTEM", "comm", "comm_protocol.c")
CHASSIS_H = os.path.join(ROOT, "SYSTEM", "safety", "chassis.h")

# ======================================================================
#  黄金向量（与 SYSTEM/comm/comm_protocol.c 中的 s_up_golden/s_down_golden 同源）
# ======================================================================
GOLDEN_UP_HEX = (
    "AA553C010100E80300000203640000009CFFFFFF7B0038FE15030A001400FFFF030109"
    "0000E3420000BA410000484100010200000000E02E4B65ADBB"
)
GOLDEN_DOWN_HEX = "AA55130207000114FA00000006FFFFFFE3E9BB"


def _up_payload_kwargs():
    """黄金上行帧使用的载荷（角度用 raw 保证逐比特可复现）"""
    return dict(
        seq=1, t_ms=1000, state=2, flags=0x03,
        speed_left=100, speed_right=-100,
        yaw_raw=123, pitch_raw=-456, roll_raw=789,
        us_left=10, us_center=20, us_right=0xFFFF, us_age_10ms=3,
        gps_fix=1, gps_sat=9,
        longitude=113.5, latitude=23.25, altitude=12.5,
        fault_code=0, reset_reason=1, imu_age_10ms=2,
        rx_err_cnt=0, tx_drop_cnt=0,
        batt_mv=12000, batt_pct=75,
    )


def _read(path):
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        return f.read()


def _define_int(text, name):
    """从 C 头文件里取 #define NAME <整数字面量>"""
    m = re.search(r"^#define\s+%s\s+(.+?)\s*(?://.*)?$" % re.escape(name),
                  text, re.MULTILINE)
    if not m:
        raise AssertionError("C 头文件里找不到 #define %s" % name)
    expr = m.group(1).strip()
    expr = re.sub(r"[uUlL]+$", "", expr)
    return int(expr, 0)


def _c_byte_array(path, name, length):
    """从 C 源文件里取 static const uint8_t name[len] = {0xAAu, ...};"""
    text = _read(path)
    m = re.search(r"%s\s*\[[^\]]*\]\s*=\s*\{(.*?)\}\s*;" % re.escape(name),
                  text, re.DOTALL)
    if not m:
        raise AssertionError("C 源文件里找不到数组 %s" % name)
    body = re.sub(r"[uUlL]+", "", m.group(1))
    vals = [int(t, 0) for t in re.findall(r"0x[0-9A-Fa-f]+|\d+", body)]
    assert len(vals) == length, (name, len(vals), length)
    return bytes(vals)


# ======================================================================
class TestCrc(unittest.TestCase):
    def test_standard_vector(self):
        """CRC-16/CCITT-FALSE 标准检查值"""
        self.assertEqual(P.crc16_ccitt(b"123456789"), 0x29B1)

    def test_empty(self):
        self.assertEqual(P.crc16_ccitt(b""), 0xFFFF)

    def test_single_bit_error_changes_crc(self):
        a = P.crc16_ccitt(bytes(range(50)))
        for bit in range(8):
            b = bytearray(range(50))
            b[17] ^= (1 << bit)
            self.assertNotEqual(a, P.crc16_ccitt(bytes(b)), "bit %d" % bit)


class TestFraming(unittest.TestCase):
    def test_lengths(self):
        self.assertEqual(P.UP_LEN, 60)
        self.assertEqual(P.DOWN_LEN, 19)
        self.assertEqual(P.UP_PAYLOAD_LEN, 53)
        self.assertEqual(P.DOWN_PAYLOAD_LEN, 12)

    def test_golden_up(self):
        self.assertEqual(P.build_up(**_up_payload_kwargs()).hex().upper(),
                         GOLDEN_UP_HEX)

    def test_golden_down(self):
        self.assertEqual(
            P.build_down(seq=7, target_left=250, target_right=-250,
                         flags=P.CMD_ENABLE, ttl_10ms=20).hex().upper(),
            GOLDEN_DOWN_HEX)

    def test_up_roundtrip(self):
        raw = P.build_up(**_up_payload_kwargs())
        f = P.parse_up(raw)
        self.assertIsNotNone(f)
        self.assertEqual(f.seq, 1)
        self.assertEqual(f.t_ms, 1000)
        self.assertEqual(f.state, 2)
        self.assertEqual(f.state_name, "RUN")
        self.assertEqual(f.speed_left, 100)
        self.assertEqual(f.speed_right, -100)
        self.assertAlmostEqual(f.yaw, 1.23, places=6)
        self.assertAlmostEqual(f.pitch, -4.56, places=6)
        self.assertAlmostEqual(f.roll, 7.89, places=6)
        self.assertEqual(f.us_left, 10)
        self.assertEqual(f.us_center, 20)
        self.assertEqual(f.us_right, P.US_INVALID)
        self.assertEqual(f.us_age_ms, 30)
        self.assertEqual(f.longitude, 113.5)
        self.assertEqual(f.latitude, 23.25)
        self.assertEqual(f.altitude, 12.5)
        self.assertEqual(f.fault_code, 0)
        self.assertEqual(f.reset_reason, 1)
        self.assertTrue(f.motion_allowed)
        self.assertEqual(f.batt_mv, 12000)
        self.assertAlmostEqual(f.batt_voltage_v, 12.0, places=6)
        self.assertEqual(f.batt_percent, 75)

    def test_us_age_never_updated(self):
        f = P.parse_up(P.build_up(us_age_10ms=0xFF))
        self.assertIsNone(f.us_age_ms)

    def test_down_roundtrip(self):
        cmd = P.parse_down(P.build_down(seq=3, target_left=-400, target_right=400,
                                        flags=P.CMD_ENABLE | P.CMD_CLEAR_FAULT,
                                        ttl_10ms=30))
        self.assertIsNotNone(cmd)
        self.assertEqual(cmd.seq, 3)
        self.assertEqual(cmd.target_left, -400)
        self.assertEqual(cmd.target_right, 400)
        self.assertTrue(cmd.enable)
        self.assertEqual(cmd.ttl_10ms, 30)

    # ---------------- 负面用例：任何一项都不能被接受 ----------------
    def _mutate(self, raw: bytes, idx: int, val: int) -> bytes:
        b = bytearray(raw)
        b[idx] = val
        return bytes(b)

    def test_reject_bad_head(self):
        raw = self._mutate(P.build_down(seq=1), 0, 0x00)
        self.assertIsNone(P.parse_down(raw))

    def test_reject_bad_len(self):
        raw = self._mutate(P.build_down(seq=1), 2, 20)
        self.assertIsNone(P.parse_down(raw))

    def test_reject_bad_type(self):
        raw = self._mutate(P.build_down(seq=1), 3, 0x01)
        self.assertIsNone(P.parse_down(raw))

    def test_reject_bad_tail(self):
        raw = self._mutate(P.build_down(seq=1), P.DOWN_LEN - 1, 0x00)
        self.assertIsNone(P.parse_down(raw))

    def test_reject_truncated(self):
        raw = P.build_down(seq=1)
        for n in (1, 5, 10, P.DOWN_LEN - 1):
            self.assertIsNone(P.parse_down(raw[:n]), "truncated to %d" % n)

    def test_reject_every_single_bit_flip(self):
        """对每一字节的每一位翻转都必须被拒收（CRC 的全部意义）"""
        raw = P.build_down(seq=9, target_left=321, target_right=-654,
                           flags=P.CMD_ENABLE, ttl_10ms=20)
        for i in range(4, P.DOWN_LEN - 1):        # 不含帧尾本身
            for bit in range(8):
                bad = self._mutate(raw, i, raw[i] ^ (1 << bit))
                self.assertIsNone(P.parse_down(bad), "byte %d bit %d 未被拒收" % (i, bit))


class TestStreamParser(unittest.TestCase):
    """解析器行为必须与固件 CommRx_Push() 一致"""

    def setUp(self):
        self.frames = [P.build_down(seq=s, target_left=s * 10, target_right=-s * 10,
                                    flags=P.CMD_ENABLE)
                       for s in range(1, 6)]

    def test_stream_consecutive(self):
        parser = P.FrameStreamParser("down")
        got = parser.feed(b"".join(self.frames))
        self.assertEqual(len(got), 5)
        for i, raw in enumerate(got):
            self.assertEqual(P.parse_down(raw).seq, i + 1)
        self.assertEqual(parser.stat_ok, 5)
        self.assertEqual(parser.stat_crc_err, 0)

    def test_byte_loss_recovery(self):
        """
        丢一个字节：允许丢帧，但绝不允许【永久失步】。
        固件与主机侧解析器必须都能在有限帧内重新对齐。
        实测（与固件自检同一组数据）：连发 6 帧、第 2 帧丢 1 字节 -> 应恢复 5 帧。
        """
        parser = P.FrameStreamParser("down")
        frame = self.frames[0]
        ok = 0
        for fr in range(6):
            for i in range(len(frame)):
                if fr == 1 and i == 5:
                    continue
                if parser.push(frame[i]) is not None:
                    ok += 1
        self.assertGreaterEqual(ok, 4, "丢字节后只恢复了 %d/6 帧" % ok)

    def test_byte_loss_recovery_distinct_frames(self):
        """同一异常发生在有差异的连续帧中：能解出的帧必须依然完整合法"""
        parser = P.FrameStreamParser("down")
        f = self.frames
        data = f[0] + f[1][:5] + f[1][6:] + f[2] + f[3] + f[4]
        got = parser.feed(data)
        self.assertGreaterEqual(len(got), 3, "恢复能力不足：%r" % [P.parse_down(g).seq for g in got])
        for raw in got:
            self.assertIsNotNone(P.parse_down(raw))
            self.assertEqual(raw[-1], P.TAIL)

    def test_noise_between_frames(self):
        parser = P.FrameStreamParser("down")
        noise = bytes([0x00, 0xFF, 0xAA, 0x41, 0x55, 0x13, 0x99, 0xAA, 0xAA])
        data = self.frames[0] + noise + self.frames[1] + bytes([0x5A]) + self.frames[2]
        got = parser.feed(data)
        self.assertEqual(len(got), 3)

    def test_half_frame_not_accepted(self):
        parser = P.FrameStreamParser("down")
        got = parser.feed(self.frames[0][:10])
        self.assertEqual(got, [])
        self.assertTrue(parser.mid_frame)

    def test_bad_crc_counted(self):
        parser = P.FrameStreamParser("down")
        bad = bytearray(self.frames[0])
        bad[8] ^= 0x01
        parser.feed(bytes(bad))
        self.assertEqual(parser.stat_ok, 0)
        self.assertEqual(parser.stat_crc_err, 1)

    def test_aa_aa_realign(self):
        """AA AA 连续出现时不能错位，紧跟的合法帧必须解出"""
        parser = P.FrameStreamParser("down")
        got = parser.feed(b"\xAA\xAA" + self.frames[0])
        self.assertEqual(len(got), 1)

    def test_burst_then_noise(self):
        """连续帧 + 尾部垃圾，不能影响前面已解出的帧"""
        parser = P.FrameStreamParser("down")
        got = parser.feed(b"".join(self.frames) + bytes(range(32)))
        self.assertEqual(len(got), 5)


class TestSeq(unittest.TestCase):
    def test_monotonic(self):
        self.assertTrue(P.seq_is_newer(0, 1))
        self.assertFalse(P.seq_is_newer(1, 1))
        self.assertFalse(P.seq_is_newer(1, 0))

    def test_wraparound(self):
        self.assertTrue(P.seq_is_newer(0xFFFF, 0))
        self.assertTrue(P.seq_is_newer(0xFFFE, 1))
        self.assertFalse(P.seq_is_newer(1, 0xFFFF))
        self.assertFalse(P.seq_is_newer(0, 0xFFFE))

    def test_replay_rejected(self):
        last = 0
        for s in (1, 2, 3):
            self.assertTrue(P.seq_is_newer(last, s))
            last = s
        for s in (1, 2, 3):                 # 重放旧命令必须被拒
            self.assertFalse(P.seq_is_newer(last, s))


class TestCHeaderConsistency(unittest.TestCase):
    """C 侧常量与 Python 侧常量必须一致，否则工具会“按自己对协议理解”发错帧"""

    @classmethod
    def setUpClass(cls):
        cls.h = _read(COMM_PROTOCOL_H)
        cls.ch = _read(CHASSIS_H)

    def test_frame_constants(self):
        self.assertEqual(_define_int(self.h, "COMM_HEAD1"), P.HEAD1)
        self.assertEqual(_define_int(self.h, "COMM_HEAD2"), P.HEAD2)
        self.assertEqual(_define_int(self.h, "COMM_TAIL"), P.TAIL)
        self.assertEqual(_define_int(self.h, "COMM_TYPE_UP"), P.TYPE_UP)
        self.assertEqual(_define_int(self.h, "COMM_TYPE_DOWN"), P.TYPE_DOWN)
        self.assertEqual(_define_int(self.h, "COMM_UP_LEN"), P.UP_LEN)
        self.assertEqual(_define_int(self.h, "COMM_DOWN_LEN"), P.DOWN_LEN)

    def test_flag_constants(self):
        self.assertEqual(_define_int(self.h, "COMM_FLAG_ENABLE"), P.CMD_ENABLE)
        self.assertEqual(_define_int(self.h, "COMM_FLAG_CLEAR_ESTOP"), P.CMD_CLEAR_ESTOP)
        self.assertEqual(_define_int(self.h, "COMM_FLAG_CLEAR_FAULT"), P.CMD_CLEAR_FAULT)
        self.assertEqual(_define_int(self.h, "COMM_FLAG_ESTOP_LATCH"), P.CMD_ESTOP_LATCH)

    def test_ttl_constants(self):
        self.assertEqual(_define_int(self.h, "COMM_DEFAULT_CMD_TTL_TICKS"),
                         P.CMD_TTL_DEFAULT_10MS)
        self.assertEqual(_define_int(self.h, "COMM_MIN_CMD_TTL_TICKS"),
                         P.CMD_TTL_MIN_10MS)
        self.assertEqual(_define_int(self.h, "COMM_MAX_CMD_TTL_TICKS"),
                         P.CMD_TTL_MAX_10MS)

    def test_chassis_limits(self):
        self.assertEqual(_define_int(self.ch, "CHASSIS_MAX_WHEEL_MMPS"),
                         P.CHASSIS_MAX_WHEEL_MMPS)
        self.assertEqual(_define_int(self.ch, "CHASSIS_MAX_CMD_MMPS"),
                         P.CHASSIS_MAX_CMD_MMPS)
        self.assertEqual(_define_int(self.ch, "CHASSIS_LINK_TIMEOUT_MS"),
                         P.LINK_TIMEOUT_MS)

    def test_up_flags_match(self):
        for name, val in (("CHASSIS_FLAG_LINK_OK", P.FLAG_LINK_OK),
                          ("CHASSIS_FLAG_MOTION_EN", P.FLAG_MOTION_EN),
                          ("CHASSIS_FLAG_ESTOP", P.FLAG_ESTOP),
                          ("CHASSIS_FLAG_OBSTACLE", P.FLAG_OBSTACLE),
                          ("CHASSIS_FLAG_IMU_STALE", P.FLAG_IMU_STALE),
                          ("CHASSIS_FLAG_US_STALE", P.FLAG_US_STALE),
                          ("CHASSIS_FLAG_FAULT", P.FLAG_FAULT),
                          ("CHASSIS_FLAG_CMD_EXPIRED", P.FLAG_CMD_EXPIRED)):
            self.assertEqual(_define_int(self.ch, name), val, name)


class TestFirmwareGoldenTable(unittest.TestCase):
    """
    固件里的黄金向量表必须与主机侧计算的一致。
    这条一旦失败，说明 C 侧自检的“期望值”实际上是错的（自检会误报 PASS）。
    """

    def test_up_golden_table_matches(self):
        c_vals = _c_byte_array(COMM_PROTOCOL_C, "s_up_golden", P.UP_LEN)
        self.assertEqual(c_vals.hex().upper(), GOLDEN_UP_HEX)

    def test_down_golden_table_matches(self):
        c_vals = _c_byte_array(COMM_PROTOCOL_C, "s_down_golden", P.DOWN_LEN)
        self.assertEqual(c_vals.hex().upper(), GOLDEN_DOWN_HEX)

    def test_c_header_length_macro_matches_golden(self):
        h = _read(COMM_PROTOCOL_H)
        self.assertEqual(_define_int(h, "COMM_UP_LEN"), len(bytes.fromhex(GOLDEN_UP_HEX)))
        self.assertEqual(_define_int(h, "COMM_DOWN_LEN"), len(bytes.fromhex(GOLDEN_DOWN_HEX)))


if __name__ == "__main__":
    unittest.main(verbosity=2)
