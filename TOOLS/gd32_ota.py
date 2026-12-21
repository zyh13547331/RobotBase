#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""X5 -> GD32 固件远程升级工具（USART2，现有 115200 通道）。

使用前提：
  * 板端已经烧好 OTA Bootloader（USER/Bootloader.uvprojx）和 App A/B；
  * 运行时必须先停掉 ROS 整机栈，释放 /dev/ttyS1（chassis_driver 独占串口）；
  * 传输期间 GD32 会复位进入 Bootloader，X5 侧只保留这一个升级进程占用串口。

用法：
  python3 TOOLS/gd32_ota.py --port /dev/ttyS1 --query
  python3 TOOLS/gd32_ota.py --port /dev/ttyS1 \
      --image OBJ_A/Template.hex --version 20261221

镜像必须是按槽位链接好的镜像：
  Slot A: 起始 0x08020000（OBJ_A/Template.hex）
  Slot B: 起始 0x08040000（OBJ_B/Template_B.hex）
脚本会根据当前 active 槽自动选择空闲槽并校验镜像地址，不匹配会拒绝。
"""

import argparse
import binascii
import os
import struct
import sys
import time
from pathlib import Path
from typing import Optional, Tuple

try:
    import serial
except ImportError:
    serial = None

_HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (_HERE, os.path.dirname(_HERE), os.path.dirname(os.path.dirname(_HERE)),
           os.path.dirname(os.path.dirname(os.path.dirname(_HERE)))):
    if os.path.isfile(os.path.join(_p, 'x5_protocol.py')):
        sys.path.insert(0, _p)
        break

from x5_protocol import (                      # noqa: E402
    OTA_OP_ENTER, OTA_OP_QUERY, OTA_OP_BEGIN, OTA_OP_DATA, OTA_OP_END,
    OTA_OP_ACTIVATE, OTA_OP_ABORT, OTA_STATUS_OK, OTA_STATUS_NAMES,
    OTA_DATA_CHUNK_MAX, OTA_STATUS_BAD_OFFSET,
    build_ota_ctrl, parse_ota_up, OtaFrameStreamParser,
)

SLOT_A_ADDR = 0x08020000
SLOT_B_ADDR = 0x08040000
SLOT_SIZE = 0x00020000
VALID_SP_RANGE = (0x20000000, 0x20020000)


class OtaError(RuntimeError):
    pass


def parse_intel_hex(path: Path) -> Tuple[int, bytes]:
    """解析 Keil 生成的 Intel HEX，返回 (起始地址, 连续二进制数据)。"""
    mem = {}
    upper = 0
    for lineno, line in enumerate(path.read_text(encoding='ascii').splitlines(), 1):
        line = line.strip()
        if not line:
            continue
        if not line.startswith(':'):
            raise OtaError(f'HEX 第 {lineno} 行格式错误')
        try:
            raw = bytes.fromhex(line[1:])
        except ValueError as exc:
            raise OtaError(f'HEX 第 {lineno} 行不是十六进制：{exc}')
        if len(raw) < 5 or (sum(raw) & 0xFF) != 0:
            raise OtaError(f'HEX 第 {lineno} 行校验失败')
        count = raw[0]
        addr = (raw[1] << 8) | raw[2]
        rectype = raw[3]
        data = raw[4:4 + count]
        if rectype == 0x00:
            for i, b in enumerate(data):
                mem[upper + addr + i] = b
        elif rectype == 0x01:
            break
        elif rectype == 0x02:
            upper = int.from_bytes(data, 'big') << 4
        elif rectype == 0x04:
            upper = int.from_bytes(data, 'big') << 16
        elif rectype in (0x03, 0x05):
            pass
        else:
            raise OtaError(f'HEX 第 {lineno} 行未知记录类型 0x{rectype:02X}')
    if not mem:
        raise OtaError('HEX 文件为空')
    start = min(mem)
    end = max(mem) + 1
    if end - start > SLOT_SIZE:
        raise OtaError(f'镜像过大：{end - start} 字节 > {SLOT_SIZE}')
    out = bytearray([0xFF]) * (end - start)
    for a, b in mem.items():
        out[a - start] = b
    return start, bytes(out)


def load_image(path: Path) -> Tuple[int, bytes]:
    if not path.is_file():
        raise OtaError(f'镜像不存在：{path}')
    if path.suffix.lower() == '.hex':
        start, data = parse_intel_hex(path)
    else:
        data = path.read_bytes()
        if len(data) < 8:
            raise OtaError('镜像过短')
        pc = struct.unpack_from('<I', data, 4)[0]
        if SLOT_A_ADDR <= (pc & ~1) < SLOT_A_ADDR + SLOT_SIZE:
            start = SLOT_A_ADDR
        elif SLOT_B_ADDR <= (pc & ~1) < SLOT_B_ADDR + SLOT_SIZE:
            start = SLOT_B_ADDR
        else:
            raise OtaError('无法从 .bin 复位向量判断槽位，请使用 .hex 或指定槽位')
    if start not in (SLOT_A_ADDR, SLOT_B_ADDR):
        raise OtaError(f'镜像链接起始地址 0x{start:08X} 不是 A/B 槽地址')
    if len(data) > SLOT_SIZE:
        raise OtaError(f'镜像过大：{len(data)} 字节 > {SLOT_SIZE}')
    sp, pc = struct.unpack_from('<II', data, 0)
    if not (VALID_SP_RANGE[0] <= sp <= VALID_SP_RANGE[1]):
        raise OtaError(f'镜像初始栈指针异常：0x{sp:08X}')
    if (pc & 1) == 0 or not (start + 8 <= (pc & ~1) < start + len(data)):
        raise OtaError(f'镜像复位向量异常：0x{pc:08X}')
    slot = 0 if start == SLOT_A_ADDR else 1
    return slot, data


class OtaClient:
    def __init__(self, port: str, baud: int = 115200, verbose: bool = False):
        self.port = port
        self.baud = baud
        self.verbose = verbose
        self.ser = None
        self.parser = OtaFrameStreamParser()
        self._rx_buf = bytearray()

    def open(self):
        if serial is None:
            raise OtaError('缺少 pyserial：pip install pyserial')
        self.ser = serial.Serial(self.port, self.baud, timeout=0.05,
                                 write_timeout=1.0)
        self.ser.reset_input_buffer()

    def close(self):
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

    def send(self, frame: bytes):
        self.ser.write(frame)
        self.ser.flush()

    def _read_some(self):
        data = self.ser.read(256)
        if data:
            self._rx_buf.extend(data)

    def wait_up(self, op: int, timeout: float = 3.0) -> Optional[object]:
        """等待匹配 op 的 OTA_UP；忽略正常遥测帧。"""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._read_some()
            while self._rx_buf:
                byte = self._rx_buf.pop(0)
                frame = self.parser.push(byte)
                if frame is None:
                    continue
                up = parse_ota_up(frame)
                if up is None:
                    continue
                if self.verbose:
                    print(f'  <- {up}')
                if up.op == op:
                    return up
            time.sleep(0.005)
        return None

    def query(self, timeout: float = 1.5):
        self.send(build_ota_ctrl(OTA_OP_QUERY))
        return self.wait_up(OTA_OP_QUERY, timeout)

    def abort(self, timeout: float = 1.5):
        """尽力发送 ABORT 结束 Bootloader 会话并回到现有 App。"""
        try:
            self.send(build_ota_ctrl(OTA_OP_ABORT))
            self.wait_up(OTA_OP_ABORT, timeout=timeout)
        except Exception:
            pass

    def wait_bootloader(self, timeout: float = 15.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            up = self.query(timeout=0.8)
            if up is not None and up.status == OTA_STATUS_OK:
                return up
            time.sleep(0.2)
        raise OtaError('等待 GD32 Bootloader 超时')

    def upgrade(self, image_path: Path, version: int,
                target_slot: Optional[int], timeout: float = 5.0):
        slot, data = load_image(image_path)
        size = len(data)
        crc = binascii.crc32(data) & 0xFFFFFFFF

        print(f'镜像: {image_path}  slot={"A" if slot == 0 else "B"}  '
              f'size={size}  crc32=0x{crc:08X}  version={version}')

        # 1) 请求 App 进入 Bootloader
        self.send(build_ota_ctrl(OTA_OP_ENTER))
        up = self.wait_up(OTA_OP_ENTER, timeout=2.0)
        if up is None:
            raise OtaError('App 未响应 ENTER（确认 X5 上 chassis_driver 已停止，'
                           '且串口正确）')
        if up.status != OTA_STATUS_OK:
            raise OtaError(f'App 拒绝进入 Bootloader：{up.status_name}')
        print(f'App 已同意进入 Bootloader（当前槽 {"A" if up.offset == 0 else "B"}，'
              f'version={up.value}）')

        # 2) 等 Bootloader 起来
        self.parser = OtaFrameStreamParser()
        self._rx_buf.clear()
        q = self.wait_bootloader(timeout=15.0)
        active = int(q.offset) & 0xFF
        print(f'Bootloader 就绪：active={"A" if active == 0 else "B"}  '
              f'version={q.value}')

        session_open = True
        activating = False
        try:
            if target_slot is None:
                target_slot = 1 - active
            if target_slot not in (0, 1):
                raise OtaError(f'非法目标槽：{target_slot}')
            if target_slot == active:
                raise OtaError('目标槽等于当前 active 槽，拒绝覆盖（无法回滚）')
            if slot != target_slot:
                raise OtaError(
                    f'镜像槽位不匹配：镜像链接在 {"A" if slot == 0 else "B"}，'
                    f'但当前应写入 {"A" if target_slot == 0 else "B"}；'
                    f'请换对应镜像（App A/B 需分别构建）')
            print(f'升级目标槽：{"A" if target_slot == 0 else "B"}')

            # 3) BEGIN（擦除目标槽，耗时可能 1~3s）
            self.send(build_ota_ctrl(OTA_OP_BEGIN, version=version, size=size,
                                     crc32=crc, target_slot=target_slot))
            up = self.wait_up(OTA_OP_BEGIN, timeout=15.0)
            if up is None or up.status != OTA_STATUS_OK:
                raise OtaError('BEGIN 失败：' +
                               (up.status_name if up else 'timeout'))
            print('目标槽擦除完成，开始传输')

            # 4) DATA：128B/块，stop-and-wait + 重试
            offset = 0
            last_report = time.monotonic()
            while offset < size:
                chunk = data[offset:offset + OTA_DATA_CHUNK_MAX]
                frame = build_ota_ctrl(OTA_OP_DATA, offset=offset, data=chunk)
                acked = False
                for attempt in range(5):
                    self.send(frame)
                    up = self.wait_up(OTA_OP_DATA, timeout=timeout)
                    if up is not None:
                        if up.status == OTA_STATUS_OK:
                            if up.offset != offset + len(chunk):
                                raise OtaError(
                                    f'DATA ACK 偏移异常：期望 '
                                    f'{offset + len(chunk)}，收到 {up.offset}')
                            acked = True
                            break
                        if (up.status == OTA_STATUS_BAD_OFFSET and
                                up.offset == offset + len(chunk)):
                            # 上一块 ACK 丢了但数据已写入
                            acked = True
                            break
                        raise OtaError(
                            f'DATA 失败 offset={offset}: {up.status_name} '
                            f'(device offset={up.offset})')
                    if self.verbose:
                        print(f'  DATA offset={offset} 超时重试 {attempt + 1}/5')
                if not acked:
                    raise OtaError(f'DATA 重试失败 offset={offset}')
                offset += len(chunk)
                now = time.monotonic()
                if self.verbose or now - last_report >= 1.0 or offset == size:
                    pct = offset * 100.0 / size
                    print(f'  进度 {offset}/{size} ({pct:.1f}%)')
                    last_report = now

            # 5) END：设备校验 CRC32 + 写 Metadata
            self.send(build_ota_ctrl(OTA_OP_END))
            up = self.wait_up(OTA_OP_END, timeout=20.0)
            if up is None or up.status != OTA_STATUS_OK:
                raise OtaError('END 校验失败：' +
                               (up.status_name if up else 'timeout'))
            print(f'镜像校验通过，已记录 pending slot '
                  f'{"A" if up.value == 0 else "B"}')

            # 6) ACTIVATE：复位并从新槽启动
            activating = True
            self.send(build_ota_ctrl(OTA_OP_ACTIVATE))
            up = self.wait_up(OTA_OP_ACTIVATE, timeout=3.0)
            if up is None or up.status != OTA_STATUS_OK:
                raise OtaError('ACTIVATE 失败：' +
                               (up.status_name if up else 'timeout'))
            print('已请求切换并复位，等待新 App 启动...')
        finally:
            if session_open and not activating:
                self.abort(timeout=1.5)

        # 7) 轮询新 App 的 QUERY，确认槽/版本
        deadline = time.monotonic() + 30.0
        self.parser = OtaFrameStreamParser()
        self._rx_buf.clear()
        started = False
        while time.monotonic() < deadline:
            up = self.query(timeout=1.0)
            if up is not None and up.status == OTA_STATUS_OK:
                if up.offset == target_slot and up.value == version:
                    print(f'新固件已启动：slot={"A" if up.offset == 0 else "B"} '
                          f'version={up.value}')
                    started = True
                    break
                if self.verbose:
                    print(f'  等待新 App... 当前 slot={up.offset} '
                          f'version={up.value}')
            time.sleep(0.3)
        if not started:
            raise OtaError('新 App 启动确认超时（请检查 USART1 调试口日志）')

        # 8) 跨过 App 5s RTC CONFIRM 窗口再确认一次，确保没有崩溃回滚
        print('等待 6s 确认新固件稳定运行...')
        drain_until = time.monotonic() + 6.0
        while time.monotonic() < drain_until:
            if self.ser is not None:
                self.ser.read(4096)
            time.sleep(0.1)
        self.parser = OtaFrameStreamParser()
        self._rx_buf.clear()
        up = self.query(timeout=1.5)
        if up is None:
            raise OtaError('新 App 稳定运行确认超时（可能已崩溃/复位）')
        if up.offset != target_slot or up.value != version:
            raise OtaError(
                f'新 App 未稳定（当前 slot={"A" if up.offset == 0 else "B"} '
                f'version={up.value}），可能已自动回滚；请检查 USART1 日志')
        print('新固件已稳定运行，升级成功。App 已置 RTC 确认；下次复位时 '
              'Bootloader 正式把 pending 提升为 active。')


def main() -> int:
    ap = argparse.ArgumentParser(description='GD32 固件 OTA（X5 USART2）')
    ap.add_argument('--port', default='/dev/ttyS1')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--query', action='store_true', help='只查询当前槽/版本')
    ap.add_argument('--image', default='', help='App 镜像 .hex 或 .bin')
    ap.add_argument('--version', type=lambda s: int(s, 0), default=0,
                    help='固件版本号（u32）')
    ap.add_argument('--slot', choices=['auto', 'A', 'B'], default='auto')
    ap.add_argument('--timeout', type=float, default=5.0)
    ap.add_argument('--verbose', '-v', action='store_true')
    args = ap.parse_args()

    if not args.query and not args.image:
        ap.error('需要 --query 或 --image')
    if args.query and args.image:
        ap.error('--query 和 --image 不要同时使用')

    client = OtaClient(args.port, args.baud, args.verbose)
    try:
        client.open()
        if args.query:
            up = client.query(timeout=2.0)
            if up is None:
                print('未收到 OTA_UP 响应（App/Bootloader 未运行或串口被占用）')
                return 1
            print(f'slot={"A" if up.offset == 0 else "B"} '
                  f'version={up.value} status={up.status_name}')
            return 0
        if args.version == 0:
            args.version = int(time.time()) & 0xFFFFFFFF
            print(f'未指定 --version，使用当前时间戳：{args.version}')
        target = None if args.slot == 'auto' else (0 if args.slot == 'A' else 1)
        client.upgrade(Path(args.image), args.version, target, args.timeout)
        return 0
    except OtaError as exc:
        print(f'✗ {exc}', file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print('\n已中断', file=sys.stderr)
        return 130
    finally:
        client.close()


if __name__ == '__main__':
    raise SystemExit(main())
