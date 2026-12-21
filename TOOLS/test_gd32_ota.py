#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""GD32 OTA 协议 / 镜像解析离线测试（不需要串口/硬件）。"""

import binascii
import os
import struct
import sys
import tempfile
from pathlib import Path

_HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (_HERE, os.path.dirname(_HERE), os.path.dirname(os.path.dirname(_HERE)),
           os.path.dirname(os.path.dirname(os.path.dirname(_HERE)))):
    if os.path.isfile(os.path.join(_p, 'x5_protocol.py')):
        sys.path.insert(0, _p)
        break

import x5_protocol as xp                    # noqa: E402
import gd32_ota as go                       # noqa: E402


def check(cond, msg):
    if not cond:
        raise AssertionError(msg)
    print(f'  PASS  {msg}')


def test_crc_and_status():
    # 与 C 侧 Ota_Crc32 相同的标准 CRC32 向量
    check(binascii.crc32(b'123456789') & 0xFFFFFFFF == 0xCBF43926,
          'CRC32 标准向量')
    check(xp.OTA_STATUS_NAMES[0] == 'OK', 'OTA 状态表')


def test_ctrl_frames():
    for op in (xp.OTA_OP_ENTER, xp.OTA_OP_QUERY, xp.OTA_OP_END,
               xp.OTA_OP_ACTIVATE, xp.OTA_OP_ABORT):
        f = xp.build_ota_ctrl(op)
        check(len(f) == 8, f'单字节 op=0x{op:02X} 帧长度=8')
        check(f[0:2] == b'\xAA\x55', '帧头 AA55')
        check(f[2] == len(f) and f[3] == xp.OTA_TYPE_CTRL, 'len/type')
        check(f[-1] == 0xBB, '帧尾 BB')
        want = struct.unpack_from('<H', f, len(f) - 3)[0]
        got = xp.crc16_ccitt(f[2:len(f) - 3])
        check(want == got, 'CRC16 正确')

    f = xp.build_ota_ctrl(xp.OTA_OP_BEGIN, version=0x11223344,
                          size=0x1234, crc32=0xAABBCCDD, target_slot=1)
    check(len(f) == 4 + 14 + 3, 'BEGIN 帧长度=21')
    check(f[4] == xp.OTA_OP_BEGIN, 'BEGIN op')
    check(struct.unpack_from('<I', f, 5)[0] == 0x11223344, 'BEGIN version')
    check(struct.unpack_from('<I', f, 9)[0] == 0x1234, 'BEGIN size')
    check(struct.unpack_from('<I', f, 13)[0] == 0xAABBCCDD, 'BEGIN crc')
    check(f[17] == 1, 'BEGIN target_slot')

    data = bytes(range(128))
    f = xp.build_ota_ctrl(xp.OTA_OP_DATA, offset=0x100, data=data)
    check(len(f) == 4 + 5 + 128 + 3, 'DATA(128B) 帧长度=140')
    check(struct.unpack_from('<I', f, 5)[0] == 0x100, 'DATA offset')
    check(f[9:9 + 128] == data, 'DATA 内容')
    try:
        xp.build_ota_ctrl(xp.OTA_OP_DATA, data=b'')
        raise AssertionError('空 DATA 应抛异常')
    except ValueError:
        print('  PASS  空 DATA 被拒绝')


def test_up_and_parser():
    f = xp.build_ota_up(xp.OTA_OP_QUERY, xp.OTA_STATUS_OK,
                        offset=1, value=0x20261221)
    check(len(f) == xp.OTA_UP_LEN, 'OTA_UP 帧长度=17')
    up = xp.parse_ota_up(f)
    check(up is not None and up.op == xp.OTA_OP_QUERY and
          up.status == xp.OTA_STATUS_OK and up.offset == 1 and
          up.value == 0x20261221, 'OTA_UP roundtrip')
    bad = bytearray(f)
    bad[8] ^= 0x01
    check(xp.parse_ota_up(bytes(bad)) is None, '单比特翻转被 CRC 拒绝')

    parser = xp.OtaFrameStreamParser()
    stream = f + xp.build_ota_up(xp.OTA_OP_END, 0, 1234, 0)
    got = parser.feed(stream)
    check(len(got) == 2, '流式解析两帧')
    check(parser.stat_ok == 2, 'parser 统计')
    # 夹带普通遥测帧（type=0x01）后仍能恢复并解析 OTA_UP
    parser2 = xp.OtaFrameStreamParser()
    up_frame = xp.build_up(seq=1, t_ms=10)
    got2 = parser2.feed(up_frame + f)
    check(len(got2) == 1 and xp.parse_ota_up(got2[0]).op == xp.OTA_OP_QUERY,
          '混入遥测帧后仍能解析 OTA_UP')


def test_hex_parse():
    # 构造一个从 0x08040000 开始的小镜像
    payload = bytes(range(32))
    lines = [':0400000008030400F2']  # 04 04 00 00 00 -> upper=0x08040000
    # 用 extension address record: type 04, 2 bytes data = 0x0804
    upper = 0x0804
    rec = bytes([2, 0, 0, 4, (upper >> 8) & 0xFF, upper & 0xFF])
    lines = [':' + (rec + bytes([(-sum(rec)) & 0xFF])).hex().upper()]
    addr = 0
    for off in range(0, len(payload), 16):
        chunk = payload[off:off + 16]
        r = bytes([len(chunk), 0, addr & 0xFF, 0]) + chunk
        r += bytes([(-sum(r)) & 0xFF])
        lines.append(':' + r.hex().upper())
        addr += len(chunk)
    lines.append(':00000001FF')
    with tempfile.NamedTemporaryFile('w', suffix='.hex', delete=False) as fh:
        fh.write('\n'.join(lines) + '\n')
        path = Path(fh.name)
    try:
        start, data = go.parse_intel_hex(path)
        check(start == 0x08040000 and data == payload, 'Intel HEX 解析')
    finally:
        path.unlink(missing_ok=True)


def main():
    print('== test CRC/status ==')
    test_crc_and_status()
    print('== test OTA_CTRL frames ==')
    test_ctrl_frames()
    print('== test OTA_UP / parser ==')
    test_up_and_parser()
    print('== test Intel HEX parse ==')
    test_hex_parse()
    print('ALL PASS')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
