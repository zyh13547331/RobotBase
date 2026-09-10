#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
RDK X5 <-> STM32F407 通信示例（与 SYSTEM/comm/comm.h 协议严格对应）

接线 : X5 TX -> STM32 PA3 (USART2_RX)
       X5 RX -> STM32 PA2 (USART2_TX)
       GND 共地（务必共地）
参数 : 115200 8N1

--------------------------------------------------------------------------
上行 0x01（STM32 -> X5，100Hz，整帧 45 字节）
  off size field
   0   2  AA 55
   2   1  len = 45
   3   1  type = 0x01
   4   2  seq           u16   帧序号，每帧 +1（回绕）
   6   2  t_ms          u16   系统运行时间 ms（低 16 位回绕，约 65.5s）
   8   4  speed_left    i32   左轮实际轮速 mm/s（带符号）
  12   4  speed_right   i32   右轮实际轮速 mm/s
  16   2  yaw           i16   偏航角 0.01°
  18   2  pitch         i16   俯仰角 0.01°
  20   2  roll          i16   横滚角 0.01°
  22   2  us_left       u16   左超声 cm，0xFFFF = 无效/超量程
  24   2  us_center     u16   中超声 cm
  26   2  us_right      u16   右超声 cm
  28   1  us_age        u8    超声数据年龄 ×10ms，0xFF = 从未更新
  29   1  gps_fix       u8    0=无效 1=单点 2=差分
  30   1  gps_sat       u8    卫星数
  31   4  longitude     f32   经度 度
  35   4  latitude      f32   纬度 度
  39   4  altitude      f32   海拔 米
  43   1  checksum      u8    = sum(frame[2:43]) & 0xFF
  44   1  tail = 0xBB

下行 0x02（X5 -> STM32，整帧 15 字节）
  off size field
   0   2  AA 55
   2   1  len = 15
   3   1  type = 0x02
   4   1  flags         u8    bit0=1 使能运动，0=停车（急停）
   5   4  target_left   i32   左轮目标轮速 mm/s
   9   4  target_right  i32   右轮目标轮速 mm/s
  13   1  checksum      u8    = sum(frame[2:13]) & 0xFF
  14   1  tail = 0xBB

注意 :
  * STM32 侧有 500ms 失联保护：这段时间内没收到合法下行帧，速度目标会被强制
    清零（停车）。所以 X5 需要【周期性】下发指令，建议 >= 20Hz。
  * 首次上电在收到第一帧指令前，STM32 目标为 0，车不会动。
  * 多字节一律小端（ARM 与 x86/ARM64 通用）。
--------------------------------------------------------------------------

依赖: pip install pyserial
"""

import struct
import threading
import time
from dataclasses import dataclass
from typing import Optional

import serial

# ======================= 协议常量 =======================
HEAD1, HEAD2, TAIL = 0xAA, 0x55, 0xBB
TYPE_UP, TYPE_DOWN = 0x01, 0x02
UP_LEN, DOWN_LEN = 45, 15

# 载荷格式：小端 <
#   seq t_ms speedL speedR yaw pitch roll usL usC usR us_age fix sat lon lat alt
UP_PAYLOAD_FMT = "<HHiihhhHHHBBBfff"   # 39 字节
UP_PAYLOAD_LEN = struct.calcsize(UP_PAYLOAD_FMT)

assert 2 + 2 + UP_PAYLOAD_LEN + 1 + 1 == UP_LEN
assert struct.calcsize("<Bii") == 9            # 下行载荷 flags + 2×i32 = 9 字节

US_INVALID = 0xFFFF


# ======================= 数据结构 =======================
@dataclass
class UpFrame:
    """一帧上行遥测（角度已换算成“度”，速度已换算成 mm/s）"""
    seq: int
    t_ms: int
    speed_left: int
    speed_right: int
    yaw: float
    pitch: float
    roll: float
    us_left: int
    us_center: int
    us_right: int
    us_age_10ms: int
    gps_fix: int
    gps_sat: int
    longitude: float
    latitude: float
    altitude: float

    @property
    def us_age_ms(self) -> Optional[int]:
        """超声波数据年龄(ms)。None = 从未更新。"""
        return None if self.us_age_10ms == 0xFF else self.us_age_10ms * 10

    @property
    def timestamp(self) -> float:
        """帧内时间戳(秒)，用于和多路/不同频率数据做时间对齐。"""
        return self.t_ms / 1000.0

    def __str__(self) -> str:
        return (f"[#{self.seq:5d} t={self.t_ms/1000:7.2f}s] "
                f"vL={self.speed_left:6d} vR={self.speed_right:6d} mm/s | "
                f"ypr={self.yaw:8.2f},{self.pitch:7.2f},{self.roll:8.2f} | "
                f"us={self.us_left},{self.us_center},{self.us_right}cm"
                f"(age={self.us_age_ms}) | "
                f"gps={self.gps_fix}/{self.gps_sat} "
                f"{self.latitude:.6f},{self.longitude:.6f} {self.altitude:.1f}m")


def crc8(payload: bytes) -> int:
    """与 STM32 侧一致的校验：逐字节累加和 & 0xFF"""
    return sum(payload) & 0xFF


# ======================= 帧构造 / 解析 =======================
def build_down(target_left: int, target_right: int, enable: bool = True) -> bytes:
    """构造下行指令帧（15 字节）"""
    body = struct.pack("<Bii", 0x01 if enable else 0x00,
                       int(target_left), int(target_right))
    frame = bytearray()
    frame += bytes([HEAD1, HEAD2, DOWN_LEN, TYPE_DOWN])
    frame += body
    frame.append(crc8(frame[2:]))       # 校验 frame[2..12]
    frame.append(TAIL)
    assert len(frame) == DOWN_LEN, len(frame)
    return bytes(frame)


def parse_up(frame: bytes) -> Optional[UpFrame]:
    """解析上行帧；校验失败返回 None"""
    if len(frame) != UP_LEN or frame[0] != HEAD1 or frame[1] != HEAD2:
        return None
    if frame[2] != UP_LEN or frame[3] != TYPE_UP or frame[UP_LEN - 1] != TAIL:
        return None
    if crc8(frame[2:UP_LEN - 2]) != frame[UP_LEN - 2]:
        return None

    (seq, t_ms, vl, vr, yaw, pitch, roll,
     usl, usc, usr, us_age, fix, sat, lon, lat, alt) = \
        struct.unpack(UP_PAYLOAD_FMT, frame[4:4 + UP_PAYLOAD_LEN])

    return UpFrame(
        seq=seq, t_ms=t_ms, speed_left=vl, speed_right=vr,
        yaw=yaw / 100.0, pitch=pitch / 100.0, roll=roll / 100.0,
        us_left=usl, us_center=usc, us_right=usr,
        us_age_10ms=us_age, gps_fix=fix, gps_sat=sat,
        longitude=lon, latitude=lat, altitude=alt,
    )


# ======================= 通信封装 =======================
class Stm32Link:
    """
    用法:
        link = Stm32Link("/dev/ttyS3", 115200)   # X5 上按实际设备名填
        link.start()
        link.set_speed(200, 200)                 # 左右轮 200 mm/s 前进
        while True:
            f = link.get_latest()                # 非阻塞取最新一帧
            if f: print(f)
            time.sleep(0.02)
        link.set_speed(0, 0, enable=False)       # 停车
        link.stop()
    """

    def __init__(self, port: str, baudrate: int = 115200,
                 cmd_period: float = 0.02, verbose: bool = False):
        self.ser = serial.Serial(port, baudrate, timeout=0.05)
        self.cmd_period = cmd_period      # 下行指令周期(秒)，须 << 0.5s 失联门限
        self.verbose = verbose

        self._lock = threading.Lock()
        self._latest: Optional[UpFrame] = None
        self._running = False
        self._thread: Optional[threading.Thread] = None

        # 指令状态
        self._target_left = 0
        self._target_right = 0
        self._enable = False

        # 统计
        self.frames_ok = 0
        self.frames_bad = 0
        self.last_rx_time = 0.0

    # ---------- 生命周期 ----------
    def start(self) -> "Stm32Link":
        self._running = True
        self._thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._thread.start()
        return self

    def stop(self) -> None:
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)
        try:
            self.set_speed(0, 0, enable=False)
            time.sleep(0.02)
        except Exception:
            pass
        self.ser.close()

    # ---------- 接收：带帧同步的字节流解析 ----------
    def _rx_loop(self) -> None:
        buf = bytearray()
        next_cmd = time.monotonic()
        while self._running:
            # 1) 收数据
            try:
                chunk = self.ser.read(256)
            except serial.SerialException:
                break
            if chunk:
                buf += chunk

                # 2) 滑窗找帧头，按 len 切帧
                while len(buf) >= UP_LEN:
                    if buf[0] != HEAD1 or buf[1] != HEAD2:
                        buf.pop(0)
                        continue
                    if buf[2] != UP_LEN:
                        # 长度不对：丢掉这个字节重新同步
                        buf.pop(0)
                        self.frames_bad += 1
                        continue
                    if buf[UP_LEN - 1] != TAIL or \
                            crc8(buf[2:UP_LEN - 2]) != buf[UP_LEN - 2]:
                        buf.pop(0)
                        self.frames_bad += 1
                        continue
                    frame = bytes(buf[:UP_LEN])
                    del buf[:UP_LEN]

                    parsed = parse_up(frame)
                    if parsed is not None:
                        with self._lock:
                            self._latest = parsed
                        self.frames_ok += 1
                        self.last_rx_time = time.monotonic()
                        if self.verbose:
                            print(parsed)

            # 3) 周期性下发指令（保证 STM32 不失联）
            now = time.monotonic()
            if now >= next_cmd:
                next_cmd = now + self.cmd_period
                self._send_cmd()

    # ---------- 发送 ----------
    def _send_cmd(self) -> None:
        with self._lock:
            tl, tr, en = self._target_left, self._target_right, self._enable
        try:
            self.ser.write(build_down(tl, tr, en))
        except serial.SerialException:
            pass

    def set_speed(self, target_left: int, target_right: int,
                  enable: bool = True) -> None:
        """设置左右轮目标轮速(mm/s)。enable=False 表示急停。"""
        with self._lock:
            self._target_left = int(target_left)
            self._target_right = int(target_right)
            self._enable = bool(enable)
        self._send_cmd()      # 立即下发一次，降低延迟

    def brake(self) -> None:
        self.set_speed(0, 0, enable=False)

    # ---------- 查询 ----------
    def get_latest(self) -> Optional[UpFrame]:
        """取最新一帧上行数据（非阻塞，取到即为最新快照）"""
        with self._lock:
            return self._latest

    def is_alive(self, timeout: float = 0.5) -> bool:
        """STM32 是否在正常上报"""
        return (time.monotonic() - self.last_rx_time) < timeout


# ======================= 自测 =======================
if __name__ == "__main__":
    import sys

    port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyS3"

    # 无硬件时可先验证编解码自洽性
    if port == "--selftest":
        f0 = UpFrame(seq=1, t_ms=12345, speed_left=200, speed_right=-200,
                     yaw=1.0, pitch=2.0, roll=3.0,
                     us_left=10, us_center=20, us_right=30,
                     us_age_10ms=2, gps_fix=1, gps_sat=8,
                     longitude=113.123456, latitude=23.123456, altitude=12.5)
        body = struct.pack(UP_PAYLOAD_FMT, f0.seq, f0.t_ms,
                           f0.speed_left, f0.speed_right,
                           int(f0.yaw * 100), int(f0.pitch * 100), int(f0.roll * 100),
                           f0.us_left, f0.us_center, f0.us_right,
                           f0.us_age_10ms, f0.gps_fix, f0.gps_sat,
                           f0.longitude, f0.latitude, f0.altitude)
        frame = bytes([HEAD1, HEAD2, UP_LEN, TYPE_UP]) + body
        frame += bytes([crc8(frame[2:]), TAIL])
        assert len(frame) == UP_LEN, len(frame)
        back = parse_up(frame)
        assert back is not None and back.speed_right == -200 and back.gps_sat == 8
        print("上行帧编解码自测通过:", back)

        d = build_down(150, -150, True)
        assert len(d) == DOWN_LEN and d[14] == TAIL
        assert crc8(d[2:13]) == d[13]
        print("下行帧构造自测通过:", d.hex(" "))
        sys.exit(0)

    link = Stm32Link(port, 115200, cmd_period=0.02, verbose=True).start()
    print(f"已打开 {port} @115200，Ctrl-C 退出")
    try:
        t0 = time.monotonic()
        while True:
            if not link.is_alive():
                print("!! 500ms 内没收到 STM32 上行帧，检查接线/波特率")
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        link.stop()
        print(f"\n统计: ok={link.frames_ok} bad={link.frames_bad}")
