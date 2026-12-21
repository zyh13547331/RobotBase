#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
RDK X5 <-> GD32F407VET6 协议编解码（与 SYSTEM/comm/comm_protocol.c 严格对应）

本模块【不依赖 pyserial】，纯编解码，便于：
  * 主机侧一致性与异常注入测试（TOOLS/test_rdk_x5_protocol.py）
  * 上位机 / 仿真 / 日志回放工具复用

======================================================================
帧结构 :  AA 55 | len | type | payload... | crc16(LE) | BB
  len   : 整帧字节数
  crc16 : CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, 不反转, 无末异或)
          范围 = frame[2 : len-3]（len/type + payload）
  多字节一律小端

上行 0x01 (STM32 -> X5, 100Hz, 57 字节)
   off size field          说明
    4   2  seq            帧序号，每帧 +1，回绕
    6   4  t_ms           系统运行时间(ms)
   10   1  state          0=BOOT 1=DISABLED 2=RUN 3=LINK_LOST 4=ESTOP
                          5=OBSTACLE 6=SENSOR_FAULT 7=FAULT
   11   1  flags          见 FLAG_*
   12   4  speed_left     左轮实际轮速 mm/s (i32)
   16   4  speed_right    右轮实际轮速 mm/s (i32)
   20   2  yaw            0.01° (i16)
   22   2  pitch          0.01° (i16)
   24   2  roll           0.01° (i16)
   26   2  us_left        cm，0xFFFF=无效
   28   2  us_center      cm
   30   2  us_right       cm
   32   1  us_age         超声数据年龄 ×10ms，0xFF=从未更新
   33   1  gps_fix        0=无效 1=单点 2=差分
   34   1  gps_sat        卫星数
   35   4  longitude       度 (f32)
   39   4  latitude        度 (f32)
   43   4  altitude        米 (f32)
   47   1  fault_code      FaultCode_t
   48   1  reset_reason    0=UNKNOWN 1=POR 2=SOFTWARE 3=IWDG 4=WWDG 5=LOWPOWER
   49   1  imu_age         IMU 数据年龄 ×10ms，0xFF=从未更新
   50   2  rx_err_cnt      下行解析错误累计（低 16 位）
   52   2  tx_drop_cnt     上行整帧被丢弃数（低 16 位）
   54   2  crc16
   56   1  tail = 0xBB

下行 0x02 (X5 -> STM32, 19 字节)
   off size field          说明
    4   2  seq            命令序号，必须【单调递增】（回绕按有符号 16 位判断）
    6   1  flags          见 FLAG_*
    7   1  ttl_10ms       命令有效期 ×10ms，0=用默认(20=200ms)，夹在 [5,100]
    8   4  target_left    左轮目标轮速 mm/s (i32)
   12   4  target_right   右轮目标轮速 mm/s (i32)
   16   2  crc16
   18   1  tail = 0xBB

======================================================================
安全语义（上位机必须知道）：
  * 下行必须【周期性】发送（建议 ≥20Hz）。STM32 侧 500ms 收不到合法帧就判失联
    并进入 LINK_LOST -> 直接安全停车（关 PWM + 清方向 + 清 PID）。
  * flags bit0=0 会进入 DISABLED（软停车，bit0 恢复 1 可自动恢复）。
  * flags bit3=1 会【锁存】急停，必须用 flags bit1=1 显式解除（且链路有效）。
  * 单帧目标超过 ±500mm/s 会在 STM32 侧被裁剪到上限；
    超过 ±2000mm/s 的原始值先被夹住再限幅。
  * 底盘还有加速度斜坡(500mm/s² 加速 / 1000mm/s² 减速)、反向保护
    （车轮还在转时不会反向驱动）与原地转向限速(CHASSIS_PIVOT_SCALE=50%)。
"""

import struct
from dataclasses import dataclass
from typing import Optional, Tuple

# ======================= 常量 =======================
HEAD1, HEAD2, TAIL = 0xAA, 0x55, 0xBB
TYPE_UP, TYPE_DOWN = 0x01, 0x02
UP_LEN, DOWN_LEN = 60, 19

# 载荷格式（小端，无对齐填充）
UP_PAYLOAD_FMT = "<HIBBiihhhHHHBBBfffBBBHHHB"   # 53 字节
DOWN_PAYLOAD_FMT = "<HBBii"                   # 12 字节
UP_PAYLOAD_LEN = struct.calcsize(UP_PAYLOAD_FMT)
DOWN_PAYLOAD_LEN = struct.calcsize(DOWN_PAYLOAD_FMT)

assert UP_PAYLOAD_LEN == 53, UP_PAYLOAD_LEN
assert DOWN_PAYLOAD_LEN == 12, DOWN_PAYLOAD_LEN
assert 4 + UP_PAYLOAD_LEN + 2 + 1 == UP_LEN
assert 4 + DOWN_PAYLOAD_LEN + 2 + 1 == DOWN_LEN

US_INVALID = 0xFFFF
BATTERY_PCT_UNKNOWN = 0xFF

# ---- 底盘状态（ChassisState_t）----
STATE_NAMES = {
    0: "BOOT", 1: "DISABLED", 2: "RUN", 3: "LINK_LOST",
    4: "ESTOP", 5: "OBSTACLE", 6: "SENSOR_FAULT", 7: "FAULT",
}

# ---- 上行 flags ----
FLAG_LINK_OK = 0x01
FLAG_MOTION_EN = 0x02
FLAG_ESTOP = 0x04
FLAG_OBSTACLE = 0x08
FLAG_IMU_STALE = 0x10
FLAG_US_STALE = 0x20
FLAG_FAULT = 0x40
FLAG_CMD_EXPIRED = 0x80

FLAG_NAMES = [
    (FLAG_LINK_OK, "LINK_OK"),
    (FLAG_MOTION_EN, "MOTION_EN"),
    (FLAG_ESTOP, "ESTOP"),
    (FLAG_OBSTACLE, "OBSTACLE"),
    (FLAG_IMU_STALE, "IMU_STALE"),
    (FLAG_US_STALE, "US_STALE"),
    (FLAG_FAULT, "FAULT"),
    (FLAG_CMD_EXPIRED, "CMD_EXPIRED"),
]

# ---- 下行 flags ----
CMD_ENABLE = 0x01        # 使能运动
CMD_CLEAR_ESTOP = 0x02   # 解除急停锁存
CMD_CLEAR_FAULT = 0x04   # 清除锁存故障
CMD_ESTOP_LATCH = 0x08   # 请求急停锁存

FAULT_NAMES = {
    0: "NONE", 1: "NMI", 2: "HARDFAULT", 3: "MEMMANAGE", 4: "BUSFAULT",
    5: "USAGEFAULT", 6: "STACK", 7: "ASSERT", 8: "IWDG_RESET",
    9: "LOOP_STALL", 10: "SENSOR_LOST",
}

RESET_REASON_NAMES = {
    0: "UNKNOWN", 1: "POR", 2: "SOFTWARE", 3: "IWDG", 4: "WWDG", 5: "LOWPOWER",
}

# ---- 底盘限幅（对应 chassis.h，仅用于上位机侧预防性检查）----
CHASSIS_MAX_WHEEL_MMPS = 500
CHASSIS_MAX_CMD_MMPS = 2000
CMD_TTL_DEFAULT_10MS = 20
CMD_TTL_MIN_10MS = 5
CMD_TTL_MAX_10MS = 100
LINK_TIMEOUT_MS = 500
CMD_PERIOD_HINT_S = 0.02   # 建议下行周期（须远小于 500ms）


# ======================= CRC =======================
def crc16_ccitt(data: bytes) -> int:
    """CRC-16/CCITT-FALSE。标准向量: crc16_ccitt(b"123456789") == 0x29B1"""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


# ======================= 数据结构 =======================
@dataclass
class UpFrame:
    """一帧上行遥测（角度已换算成“度”）"""
    seq: int
    t_ms: int
    state: int
    flags: int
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
    fault_code: int
    reset_reason: int
    imu_age_10ms: int
    rx_err_cnt: int
    tx_drop_cnt: int
    batt_mv: int = 0
    batt_pct: int = BATTERY_PCT_UNKNOWN

    @property
    def state_name(self) -> str:
        return STATE_NAMES.get(self.state, f"?{self.state}")

    @property
    def flag_names(self) -> list:
        return [n for bit, n in FLAG_NAMES if self.flags & bit]

    @property
    def us_age_ms(self) -> Optional[int]:
        """超声波数据年龄(ms)。None = 从未更新。"""
        return None if self.us_age_10ms == 0xFF else self.us_age_10ms * 10

    @property
    def imu_age_ms(self) -> Optional[int]:
        return None if self.imu_age_10ms == 0xFF else self.imu_age_10ms * 10

    @property
    def batt_voltage_v(self) -> Optional[float]:
        """电池电压(v)。None = 采样未就绪。"""
        return None if self.batt_mv == 0 else self.batt_mv / 1000.0

    @property
    def batt_percent(self) -> Optional[int]:
        """电量百分比。None = 未知。"""
        return None if self.batt_pct == BATTERY_PCT_UNKNOWN else self.batt_pct

    @property
    def batt_text(self) -> str:
        v = self.batt_voltage_v
        p = self.batt_percent
        return "-" if v is None else f"{v:.2f}V/{'?' if p is None else p}%"

    @property
    def motion_allowed(self) -> bool:
        """底盘是否真的在受控运行（不是"收到使能"就算）"""
        return (self.state == 2) and bool(self.flags & FLAG_MOTION_EN)
    def __str__(self) -> str:
        return (f"[#{self.seq:5d} t={self.t_ms/1000:8.2f}s {self.state_name:12s} "
                f"fl={','.join(self.flag_names) or '-':40s}] "
                f"vL={self.speed_left:6d} vR={self.speed_right:6d}mm/s "
                f"us={self.us_left},{self.us_center},{self.us_right}cm(age={self.us_age_ms}) "
                f"gps={self.gps_fix}/{self.gps_sat} batt={self.batt_text} "
                f"fault={FAULT_NAMES.get(self.fault_code, self.fault_code)}")


@dataclass
class DownCmd:
    """一帧下行指令"""
    seq: int = 0
    flags: int = 0
    ttl_10ms: int = 0
    target_left: int = 0
    target_right: int = 0

    @property
    def enable(self) -> bool:
        return bool(self.flags & CMD_ENABLE)

    def __str__(self) -> str:
        return (f"seq={self.seq} flags=0x{self.flags:02X} ttl={self.ttl_10ms} "
                f"tgtL={self.target_left} tgtR={self.target_right}")


# ======================= 帧构造 =======================
def build_down(seq: int, target_left: int = 0, target_right: int = 0,
               flags: int = 0, ttl_10ms: int = 0) -> bytes:
    """构造下行指令帧（19 字节）"""
    body = struct.pack(DOWN_PAYLOAD_FMT,
                       seq & 0xFFFF, flags & 0xFF, ttl_10ms & 0xFF,
                       int(target_left), int(target_right))
    frame = bytearray([HEAD1, HEAD2, DOWN_LEN, TYPE_DOWN]) + body
    frame += struct.pack("<H", crc16_ccitt(bytes(frame[2:])))
    frame.append(TAIL)
    assert len(frame) == DOWN_LEN, len(frame)
    return bytes(frame)


def build_up(seq: int = 1, t_ms: int = 0, state: int = 2, flags: int = 0x03,
             speed_left: int = 0, speed_right: int = 0,
             yaw: float = 0.0, pitch: float = 0.0, roll: float = 0.0,
             yaw_raw: Optional[int] = None, pitch_raw: Optional[int] = None,
             roll_raw: Optional[int] = None,
             us_left: int = US_INVALID, us_center: int = US_INVALID,
             us_right: int = US_INVALID, us_age_10ms: int = 0,
             gps_fix: int = 0, gps_sat: int = 0,
             longitude: float = 0.0, latitude: float = 0.0, altitude: float = 0.0,
             fault_code: int = 0, reset_reason: int = 1, imu_age_10ms: int = 0,
             rx_err_cnt: int = 0, tx_drop_cnt: int = 0,
             batt_mv: int = 0, batt_pct: int = BATTERY_PCT_UNKNOWN) -> bytes:
    """
    构造上行帧（60 字节）。用于测试与回放，固件侧由 Comm_EncodeUp 实现。

    角度字段单位是 0.01°：默认用 yaw/pitch/roll 传“度”并四舍五入到 0.01°；
    需要逐字节精确复现（如黄金向量测试）时改用 yaw_raw/pitch_raw/roll_raw
    直接传 0.01° 的整数值，避免浮点取整差异。
    """
    yaw_v = yaw_raw if yaw_raw is not None else int(round(yaw * 100))
    pitch_v = pitch_raw if pitch_raw is not None else int(round(pitch * 100))
    roll_v = roll_raw if roll_raw is not None else int(round(roll * 100))

    body = struct.pack(
        UP_PAYLOAD_FMT,
        seq & 0xFFFF, t_ms & 0xFFFFFFFF, state & 0xFF, flags & 0xFF,
        int(speed_left), int(speed_right),
        int(yaw_v), int(pitch_v), int(roll_v),
        us_left & 0xFFFF, us_center & 0xFFFF, us_right & 0xFFFF,
        us_age_10ms & 0xFF, gps_fix & 0xFF, gps_sat & 0xFF,
        float(longitude), float(latitude), float(altitude),
        fault_code & 0xFF, reset_reason & 0xFF, imu_age_10ms & 0xFF,
        rx_err_cnt & 0xFFFF, tx_drop_cnt & 0xFFFF,
        batt_mv & 0xFFFF, batt_pct & 0xFF,
    )
    frame = bytearray([HEAD1, HEAD2, UP_LEN, TYPE_UP]) + body
    frame += struct.pack("<H", crc16_ccitt(bytes(frame[2:])))
    frame.append(TAIL)
    assert len(frame) == UP_LEN, len(frame)
    return bytes(frame)


# ======================= 帧解析 =======================
def parse_up(frame: bytes) -> Optional[UpFrame]:
    """解析上行帧；任何校验失败返回 None"""
    if len(frame) != UP_LEN:
        return None
    if frame[0] != HEAD1 or frame[1] != HEAD2:
        return None
    if frame[2] != UP_LEN or frame[3] != TYPE_UP or frame[UP_LEN - 1] != TAIL:
        return None
    if crc16_ccitt(frame[2:UP_LEN - 3]) != struct.unpack_from("<H", frame, UP_LEN - 3)[0]:
        return None

    (seq, t_ms, state, flags, vl, vr, yaw, pitch, roll,
     usl, usc, usr, us_age, fix, sat, lon, lat, alt,
     fault, reset, imu_age, rx_err, tx_drop, batt_mv, batt_pct) = struct.unpack(
        UP_PAYLOAD_FMT, frame[4:4 + UP_PAYLOAD_LEN])

    return UpFrame(
        seq=seq, t_ms=t_ms, state=state, flags=flags,
        speed_left=vl, speed_right=vr,
        yaw=yaw / 100.0, pitch=pitch / 100.0, roll=roll / 100.0,
        us_left=usl, us_center=usc, us_right=usr, us_age_10ms=us_age,
        gps_fix=fix, gps_sat=sat,
        longitude=lon, latitude=lat, altitude=alt,
        fault_code=fault, reset_reason=reset, imu_age_10ms=imu_age,
        rx_err_cnt=rx_err, tx_drop_cnt=tx_drop,
        batt_mv=batt_mv, batt_pct=batt_pct,
    )


def parse_down(frame: bytes) -> Optional[DownCmd]:
    """解析下行帧；任何校验失败返回 None（用于测试/回环验证）"""
    if len(frame) != DOWN_LEN:
        return None
    if frame[0] != HEAD1 or frame[1] != HEAD2:
        return None
    if frame[2] != DOWN_LEN or frame[3] != TYPE_DOWN or frame[DOWN_LEN - 1] != TAIL:
        return None
    if crc16_ccitt(frame[2:DOWN_LEN - 3]) != struct.unpack_from("<H", frame, DOWN_LEN - 3)[0]:
        return None
    seq, flags, ttl, tl, tr = struct.unpack(DOWN_PAYLOAD_FMT, frame[4:4 + DOWN_PAYLOAD_LEN])
    return DownCmd(seq=seq, flags=flags, ttl_10ms=ttl, target_left=tl, target_right=tr)


# ======================= 增量解析器（镜像 C 侧状态机）=======================
class FrameStreamParser:
    """
    与 C 侧 CommRx_Push() 行为一致的字节流解析器，用于：
      * 丢字节 / 插噪 / 半帧 / 连续帧 / 校验错 的行为验证
      * 日志与上位机的 Rx 侧复用

    统计字段与 CommRx_t 同名，便于比对固件上报的 rx_err_cnt。
    """

    RX_H1, RX_H2, RX_LEN, RX_TYPE, RX_PAYLOAD, RX_CRC1, RX_CRC2, RX_TAIL = range(8)

    def __init__(self, expect: str = "down"):
        assert expect in ("down", "up")
        self.expect = expect
        self.length = DOWN_LEN if expect == "down" else UP_LEN
        self.type = TYPE_DOWN if expect == "down" else TYPE_UP
        self.state = self.RX_H1
        self.idx = 0
        self.buf = bytearray(self.length)
        self.stat_ok = 0
        self.stat_crc_err = 0
        self.stat_len_err = 0
        self.stat_type_err = 0
        self.stat_tail_err = 0
        self.stat_resync = 0

    def _abort(self, byte: int) -> None:
        """丢弃当前半帧；若本字节可能是新帧头则保留，避免丢掉紧跟的帧"""
        self.state = self.RX_H1
        self.idx = 0
        if byte == HEAD1:
            self.buf[0] = byte
            self.idx = 1
            self.state = self.RX_H2

    def push(self, byte: int) -> Optional[bytes]:
        """喂入一个字节；返回完整合法帧的字节串，否则 None"""
        s = self.state

        if s == self.RX_H1:
            if byte == HEAD1:
                self.buf[0] = byte
                self.idx = 1
                self.state = self.RX_H2

        elif s == self.RX_H2:
            if byte == HEAD2:
                self.buf[1] = byte
                self.idx = 2
                self.state = self.RX_LEN
            elif byte == HEAD1:
                self.buf[0] = byte
                self.idx = 1
            else:
                self.state = self.RX_H1

        elif s == self.RX_LEN:
            if byte != self.length:
                self.stat_len_err += 1
                self._abort(byte)
            else:
                self.buf[self.idx] = byte
                self.idx += 1
                self.state = self.RX_TYPE

        elif s == self.RX_TYPE:
            if byte != self.type:
                self.stat_type_err += 1
                self._abort(byte)
            else:
                self.buf[self.idx] = byte
                self.idx += 1
                self.state = self.RX_PAYLOAD

        elif s == self.RX_PAYLOAD:
            if self.idx >= self.length:
                self.stat_resync += 1
                self._abort(byte)
            else:
                self.buf[self.idx] = byte
                self.idx += 1
                if self.idx >= self.length - 3:
                    self.state = self.RX_CRC1

        elif s == self.RX_CRC1:
            self.buf[self.idx] = byte
            self.idx += 1
            self.state = self.RX_CRC2

        elif s == self.RX_CRC2:
            self.buf[self.idx] = byte
            self.idx += 1
            self.state = self.RX_TAIL

        elif s == self.RX_TAIL:
            if byte != TAIL:
                self.stat_tail_err += 1
                self._abort(byte)
                return None
            if self.idx != self.length - 1:
                self.stat_resync += 1
                self._abort(byte)
                return None
            want = crc16_ccitt(bytes(self.buf[2:self.length - 3]))
            got = struct.unpack_from("<H", self.buf, self.length - 3)[0]
            if want != got:
                self.stat_crc_err += 1
                self._abort(byte)
                return None
            self.buf[self.idx] = byte          # 存入帧尾，保证返回的是完整整帧
            self.stat_ok += 1
            self.idx = 0
            self.state = self.RX_H1
            return bytes(self.buf)

        return None

    def feed(self, data: bytes) -> list:
        """喂入一段字节，返回其中解析出的所有合法帧"""
        out = []
        for b in data:
            f = self.push(b)
            if f is not None:
                out.append(f)
        return out

    @property
    def mid_frame(self) -> bool:
        return self.state != self.RX_H1


# ======================= 固件 OTA 协议（X5 <-> GD32 Bootloader）=======================
OTA_TYPE_CTRL = 0x10
OTA_TYPE_UP = 0x12
OTA_FRAME_MAX = 255
OTA_DATA_CHUNK_MAX = 128
OTA_UP_LEN = 17

OTA_OP_ENTER = 0x01
OTA_OP_QUERY = 0x02
OTA_OP_BEGIN = 0x03
OTA_OP_DATA = 0x04
OTA_OP_END = 0x05
OTA_OP_ACTIVATE = 0x06
OTA_OP_ABORT = 0x07

OTA_STATUS_OK = 0x00
OTA_STATUS_BAD_CMD = 0x01
OTA_STATUS_BAD_ARG = 0x02
OTA_STATUS_FLASH_ERR = 0x03
OTA_STATUS_CRC_ERR = 0x04
OTA_STATUS_NO_SESSION = 0x05
OTA_STATUS_BAD_OFFSET = 0x06
OTA_STATUS_TOO_LARGE = 0x07
OTA_STATUS_BUSY = 0x08

OTA_STATUS_NAMES = {
    0: "OK", 1: "BAD_CMD", 2: "BAD_ARG", 3: "FLASH_ERR", 4: "CRC_ERR",
    5: "NO_SESSION", 6: "BAD_OFFSET", 7: "TOO_LARGE", 8: "BUSY",
}


@dataclass
class OtaUp:
    op: int
    status: int
    offset: int
    value: int

    @property
    def status_name(self) -> str:
        return OTA_STATUS_NAMES.get(self.status, f"?{self.status}")

    def __str__(self) -> str:
        return (f"OTA_UP op=0x{self.op:02X} status={self.status_name} "
                f"offset={self.offset} value=0x{self.value:08X}")


def _ota_frame(ftype: int, payload: bytes) -> bytes:
    total = 4 + len(payload) + 3
    if total > OTA_FRAME_MAX:
        raise ValueError("OTA frame too large")
    frame = bytearray([HEAD1, HEAD2, total, ftype]) + payload
    frame += struct.pack("<H", crc16_ccitt(bytes(frame[2:])))
    frame.append(TAIL)
    return bytes(frame)


def build_ota_ctrl(op: int, version: int = 0, size: int = 0,
                   crc32: int = 0, target_slot: int = 0,
                   offset: int = 0, data: bytes = b"") -> bytes:
    """构造 OTA_CTRL 帧（X5 -> GD32 Bootloader/App）"""
    if op == OTA_OP_BEGIN:
        payload = struct.pack("<BIIIB", op, version & 0xFFFFFFFF,
                              size & 0xFFFFFFFF, crc32 & 0xFFFFFFFF,
                              target_slot & 0xFF)
    elif op == OTA_OP_DATA:
        if not data or len(data) > OTA_DATA_CHUNK_MAX:
            raise ValueError("OTA data chunk must be 1..128 bytes")
        payload = struct.pack("<BI", op, offset & 0xFFFFFFFF) + bytes(data)
    else:
        payload = bytes([op & 0xFF])
    return _ota_frame(OTA_TYPE_CTRL, payload)


def build_ota_up(op: int, status: int = OTA_STATUS_OK,
                 offset: int = 0, value: int = 0) -> bytes:
    """构造 OTA_UP 帧（参考实现/测试用，固件侧由 Ota_BuildUp 生成）"""
    payload = struct.pack("<BBII", op & 0xFF, status & 0xFF,
                          offset & 0xFFFFFFFF, value & 0xFFFFFFFF)
    return _ota_frame(OTA_TYPE_UP, payload)


def parse_ota_up(frame: bytes) -> Optional[OtaUp]:
    if len(frame) != OTA_UP_LEN:
        return None
    if frame[0] != HEAD1 or frame[1] != HEAD2:
        return None
    if frame[2] != OTA_UP_LEN or frame[3] != OTA_TYPE_UP or frame[-1] != TAIL:
        return None
    if crc16_ccitt(frame[2:OTA_UP_LEN - 3]) != struct.unpack_from(
            "<H", frame, OTA_UP_LEN - 3)[0]:
        return None
    op, status, offset, value = struct.unpack_from("<BBII", frame, 4)
    return OtaUp(op=op, status=status, offset=offset, value=value)


class OtaFrameStreamParser:
    """可变长度 OTA 帧流解析器（按 len 字段收帧，供 X5 收 OTA_UP 使用）"""

    RX_H1, RX_H2, RX_LEN, RX_TYPE, RX_PAYLOAD, RX_CRC1, RX_CRC2, RX_TAIL = range(8)

    def __init__(self, expect_type: int = OTA_TYPE_UP):
        self.expect_type = expect_type
        self.state = self.RX_H1
        self.idx = 0
        self.length = 0
        self.buf = bytearray(OTA_FRAME_MAX)
        self.stat_ok = 0
        self.stat_crc_err = 0
        self.stat_len_err = 0
        self.stat_type_err = 0
        self.stat_tail_err = 0

    def _abort(self, byte: int) -> None:
        self.state = self.RX_H1
        self.idx = 0
        if byte == HEAD1:
            self.buf[0] = byte
            self.idx = 1
            self.state = self.RX_H2

    def push(self, byte: int) -> Optional[bytes]:
        s = self.state
        if s == self.RX_H1:
            if byte == HEAD1:
                self.buf[0] = byte
                self.idx = 1
                self.state = self.RX_H2
        elif s == self.RX_H2:
            if byte == HEAD2:
                self.buf[1] = byte
                self.idx = 2
                self.state = self.RX_LEN
            else:
                self._abort(byte)
        elif s == self.RX_LEN:
            self.length = byte
            if self.length < 8 or self.length > OTA_FRAME_MAX:
                self.stat_len_err += 1
                self._abort(byte)
            else:
                self.buf[2] = byte
                self.idx = 3
                self.state = self.RX_TYPE
        elif s == self.RX_TYPE:
            if byte != self.expect_type:
                self.stat_type_err += 1
                self._abort(byte)
            else:
                self.buf[3] = byte
                self.idx = 4
                self.state = self.RX_PAYLOAD
        elif s == self.RX_PAYLOAD:
            self.buf[self.idx] = byte
            self.idx += 1
            if self.idx >= self.length - 3:
                self.state = self.RX_CRC1
        elif s == self.RX_CRC1:
            self.buf[self.idx] = byte
            self.idx += 1
            self.state = self.RX_CRC2
        elif s == self.RX_CRC2:
            self.buf[self.idx] = byte
            self.idx += 1
            self.state = self.RX_TAIL
        elif s == self.RX_TAIL:
            if byte != TAIL:
                self.stat_tail_err += 1
                self._abort(byte)
                return None
            self.buf[self.idx] = byte
            want = crc16_ccitt(bytes(self.buf[2:self.length - 3]))
            got = struct.unpack_from("<H", self.buf, self.length - 3)[0]
            if want != got:
                self.stat_crc_err += 1
                self._abort(byte)
                return None
            self.stat_ok += 1
            frame = bytes(self.buf[:self.length])
            self.idx = 0
            self.state = self.RX_H1
            return frame
        return None

    def feed(self, data: bytes) -> list:
        out = []
        for b in data:
            f = self.push(b)
            if f is not None:
                out.append(f)
        return out


def seq_is_newer(last: int, seq: int) -> bool:
    """与 C 侧 CommSeq_IsNewer() 一致：有符号 16 位回绕语义"""
    d = (seq - last) & 0xFFFF
    return 0 < d < 0x8000


def ticks_to_ms(t: int) -> float:
    return t * 10.0


__all__ = [
    "HEAD1", "HEAD2", "TAIL", "TYPE_UP", "TYPE_DOWN", "UP_LEN", "DOWN_LEN",
    "US_INVALID", "STATE_NAMES", "FAULT_NAMES",
    "RESET_REASON_NAMES", "FLAG_NAMES",
    "FLAG_LINK_OK", "FLAG_MOTION_EN", "FLAG_ESTOP", "FLAG_OBSTACLE",
    "FLAG_IMU_STALE", "FLAG_US_STALE", "FLAG_FAULT", "FLAG_CMD_EXPIRED",
    "CMD_ENABLE", "CMD_CLEAR_ESTOP", "CMD_CLEAR_FAULT", "CMD_ESTOP_LATCH",
    "CHASSIS_MAX_WHEEL_MMPS", "CHASSIS_MAX_CMD_MMPS",
    "CMD_TTL_DEFAULT_10MS", "CMD_TTL_MIN_10MS", "CMD_TTL_MAX_10MS",
    "LINK_TIMEOUT_MS", "CMD_PERIOD_HINT_S",
    "crc16_ccitt", "UpFrame", "DownCmd",
    "build_up", "build_down", "parse_up", "parse_down",
    "FrameStreamParser", "seq_is_newer", "ticks_to_ms",
    "OTA_TYPE_CTRL", "OTA_TYPE_UP", "OTA_FRAME_MAX", "OTA_DATA_CHUNK_MAX",
    "OTA_UP_LEN", "OTA_OP_ENTER", "OTA_OP_QUERY", "OTA_OP_BEGIN",
    "OTA_OP_DATA", "OTA_OP_END", "OTA_OP_ACTIVATE", "OTA_OP_ABORT",
    "OTA_STATUS_OK", "OTA_STATUS_BAD_CMD", "OTA_STATUS_BAD_ARG",
    "OTA_STATUS_FLASH_ERR", "OTA_STATUS_CRC_ERR", "OTA_STATUS_NO_SESSION",
    "OTA_STATUS_BAD_OFFSET", "OTA_STATUS_TOO_LARGE", "OTA_STATUS_BUSY",
    "OTA_STATUS_NAMES", "OtaUp", "build_ota_ctrl", "build_ota_up",
    "parse_ota_up", "OtaFrameStreamParser",
]
