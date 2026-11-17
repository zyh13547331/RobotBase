#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
RDK X5 <-> GD32F407VET6 通信示例 / CLI

接线 : X5 TX -> GD32 PA3 (USART2_RX)
       X5 RX -> GD32 PA2 (USART2_TX)
       GND 共地（务必共地）
参数 : 115200 8N1

协议 : 见 TOOLS/x5_protocol.py 与 TOOLS/PROTOCOL.md（本文档不再重复字段表，
       避免与固件/测试两处维护、各自漂移）。
       固件侧对应 SYSTEM/comm/comm_protocol.h。

安全语义（用这个工具进行台架测试前必须知道）：
  * 下行必须【周期性】发送（默认 20ms）。固件 500ms 收不到合法帧就判失联，
    进入 LINK_LOST 并直接安全停车（关 PWM + 清方向 + 清 PID，不是“把目标写成0”）。
  * flags bit0=0 -> DISABLED（软停车，恢复 bit0 可自动恢复）。
  * flags bit3=1 -> 锁存急停，必须用 bit1=1 显式解除。
  * 上行帧带 state 与 flags，能直接看出底盘处于哪种安全状态，
    判断“车是否能动”要看 state==RUN，而不是“我发了使能”。
  * 本工具会检查上行 seq 连续性：有缺帧会报出来（丢帧≠通信正常）。

依赖: pip install pyserial
运行: python rdk_x5_comm.py --selftest         # 离线自检（无需硬件）
      python rdk_x5_comm.py COM7               # Windows
      python rdk_x5_comm.py /dev/ttyS1 --speed 200
"""

import os
import sys
import threading
import time
from typing import Optional

import serial

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from x5_protocol import (          # noqa: E402
    CMD_ENABLE, CMD_CLEAR_ESTOP, CMD_CLEAR_FAULT, CMD_ESTOP_LATCH,
    CHASSIS_MAX_WHEEL_MMPS, LINK_TIMEOUT_MS,
    UpFrame, DownCmd, build_down, parse_up, FrameStreamParser,
)


# ======================= 命令序号的持久化 =======================
# 固件对下行命令做重放保护：只接受序号【比上次更靠前】的命令，且该检查
# 跨会话有效——客户端重启不会让固件忘记上次的序号。
# 因此客户端若每次启动都从 0 重新计数，新会话的命令会被全部当成旧命令
# 丢弃，直到自己的计数追平上次会话的结束值；表现就是"启动后若干秒内
# 底盘停在 DISABLED、车不动"，且这段盲区时长等于上次会话的长度。
# 这里把序号落盘，并在每次启动时再向前预留一段，彻底消除该盲区。

SEQ_JUMP = 2000            # 启动时相对上次落盘值的预留量（≈40s @20ms 周期）
SEQ_SAVE_INTERVAL = 10.0   # 运行中每隔多少秒把当前序号落盘一次


def _seq_file_default() -> str:
    return os.path.join(os.path.dirname(os.path.abspath(__file__)),
                        ".rdk_x5_seq")


def _load_seq(path: str) -> int:
    try:
        with open(path, "r", encoding="ascii") as f:
            return int(f.read().strip()) & 0xFFFF
    except Exception:
        return 0


def _save_seq(path: str, seq: int) -> None:
    try:
        tmp = path + ".tmp"
        with open(tmp, "w", encoding="ascii") as f:
            f.write(str(seq & 0xFFFF))
        os.replace(tmp, path)
    except Exception:
        pass


# ======================= 通信封装 =======================
class Stm32Link:
    """
    用法:
        link = Stm32Link("/dev/ttyS1", 115200)   # X5 上按实际设备名填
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
                 cmd_period: float = 0.02, verbose: bool = False,
                 seq_file: Optional[str] = None):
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
        self._flags = 0               # 附加命令位（解除急停/故障等，发一次后清除）
        # 命令序号必须单调递增，且要跨会话续上：固件的重放保护记得上次会话的
        # 序号，从 0 重新计数会让新会话的命令被判成旧命令而丢弃。
        self._seq_file = seq_file or _seq_file_default()
        self._seq = (_load_seq(self._seq_file) + SEQ_JUMP) & 0xFFFF
        _save_seq(self._seq_file, self._seq)
        self._last_seq_save = time.monotonic()
        self._tx_paused = False       # True 时暂停周期下行（失联测试用）

        # 统计
        self.frames_ok = 0
        self.frames_bad = 0
        self.last_rx_time = 0.0
        self.seq_gaps = 0             # 上行缺帧次数
        self.last_seq: Optional[int] = None
        self.state_changes: list = []  # [(t, state_name)]
        self._last_state: Optional[int] = None
        self._parser = FrameStreamParser("up")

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
        _save_seq(self._seq_file, self._seq)

    # ---------- 接收：带帧同步的字节流解析 ----------
    def _rx_loop(self) -> None:
        next_cmd = time.monotonic()
        while self._running:
            # 1) 收数据
            try:
                chunk = self.ser.read(256)
            except serial.SerialException:
                break

            if chunk:
                # 2) 逐字节喂解析器（与固件 CommRx_Push 同构）
                for raw in self._parser.feed(chunk):
                    parsed = parse_up(raw)
                    if parsed is None:
                        self.frames_bad += 1
                        continue

                    # 序号连续性：丢帧不等于通信正常，必须显式报出来
                    if self.last_seq is not None:
                        expect = (self.last_seq + 1) & 0xFFFF
                        if parsed.seq != expect:
                            self.seq_gaps += 1
                            if self.verbose:
                                print(f"!! 上行缺帧: 期望 #{expect} 实收 #{parsed.seq}")
                    self.last_seq = parsed.seq

                    # 状态迁移记录（安全相关，值得单独立存）
                    if parsed.state != self._last_state:
                        self._last_state = parsed.state
                        self.state_changes.append(
                            (time.monotonic(), parsed.state_name))
                        if self.verbose:
                            print(f"** 底盘状态 -> {parsed.state_name} "
                                  f"flags={parsed.flag_names}")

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
            if self._tx_paused:
                return
            tl, tr, en = self._target_left, self._target_right, self._enable
            extra = self._flags
            self._seq = (self._seq + 1) & 0xFFFF
            seq = self._seq
            self._flags = 0                      # 一次性命令位下发一次即可
            flags = (CMD_ENABLE if en else 0) | extra

        try:
            self.ser.write(build_down(seq=seq, target_left=tl, target_right=tr,
                                      flags=flags, ttl_10ms=0))   # 0 = 用固件默认
        except serial.SerialException:
            pass

        # 运行中定期落盘，避免进程被强杀时序号推进量丢失（预留量可覆盖）
        now = time.monotonic()
        if now - self._last_seq_save >= SEQ_SAVE_INTERVAL:
            self._last_seq_save = now
            _save_seq(self._seq_file, self._seq)

    def set_speed(self, target_left: int, target_right: int,
                  enable: bool = True) -> None:
        """
        设置左右轮目标轮速(mm/s)。enable=False 表示软停车（DISABLED）。
        超过 ±CHASSIS_MAX_WHEEL_MMPS 的值固件会裁剪，这里先警告一下。
        """
        if abs(target_left) > CHASSIS_MAX_WHEEL_MMPS or abs(target_right) > CHASSIS_MAX_WHEEL_MMPS:
            print(f"[warn] 目标超过底盘上限 ±{CHASSIS_MAX_WHEEL_MMPS}mm/s，固件会裁剪")
        with self._lock:
            self._target_left = int(target_left)
            self._target_right = int(target_right)
            self._enable = bool(enable)
        self._send_cmd()      # 立即下发一次，降低延迟

    def brake(self) -> None:
        """软停车（保留链路，可自动恢复）"""
        self.set_speed(0, 0, enable=False)

    # ---------- 供故障注入/验收测试使用的底层接口 ----------
    def pause_tx(self, paused: bool = True) -> None:
        """暂停/恢复周期性下行（用于验证失联保护）"""
        with self._lock:
            self._tx_paused = bool(paused)

    def send_raw(self, data: bytes) -> None:
        """直接写原始字节（用于发送损坏帧/半帧/噪声）"""
        try:
            self.ser.write(data)
        except serial.SerialException:
            pass

    def flush_input(self) -> None:
        try:
            self.ser.reset_input_buffer()
        except Exception:
            pass

    def estop(self) -> None:
        """急停【锁存】：必须用 clear_estop() 或复位才能解除"""
        with self._lock:
            self._flags |= CMD_ESTOP_LATCH
            self._target_left = 0
            self._target_right = 0
            self._enable = False
        self._send_cmd()

    def clear_estop(self) -> None:
        """解除急停锁存（应在确认现场安全后调用）"""
        with self._lock:
            self._flags |= CMD_CLEAR_ESTOP
        self._send_cmd()

    def clear_fault(self) -> None:
        """清除锁存故障（如上一次是看门狗复位）"""
        with self._lock:
            self._flags |= CMD_CLEAR_FAULT
        self._send_cmd()

    # ---------- 查询 ----------
    def get_latest(self) -> Optional[UpFrame]:
        """取最新一帧上行数据（非阻塞，取到即为最新快照）"""
        with self._lock:
            return self._latest

    def is_alive(self, timeout: float = LINK_TIMEOUT_MS / 1000.0) -> bool:
        """STM32 是否在正常上报（默认按固件的 500ms 失联门限）"""
        if self.last_rx_time == 0.0:
            return False
        return (time.monotonic() - self.last_rx_time) < timeout

    def wait_state(self, name: str, timeout: float = 2.0) -> bool:
        """等待底盘进入指定状态（测试用），返回是否等到"""
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            f = self.get_latest()
            if f is not None and f.state_name == name:
                return True
            time.sleep(0.01)
        return False


# ======================= CLI =======================
if __name__ == "__main__":
    import argparse

    ap = argparse.ArgumentParser(description="RDK X5 <-> STM32 通信示例/CLI")
    ap.add_argument("port", nargs="?", default="/dev/ttyS1", help="串口设备，如 COM7 或 /dev/ttyS1")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--speed", type=int, default=0, help="左右轮目标 mm/s（正=前进）")
    ap.add_argument("--right-speed", type=int, default=None, help="右轮单独目标 mm/s")
    ap.add_argument("--period", type=float, default=0.02, help="下行周期(s)，须 << 0.5")
    ap.add_argument("--duration", type=float, default=0.0, help="运行时长(s)，0=直到 Ctrl-C")
    ap.add_argument("--selftest", action="store_true", help="只做离线编解码自检，不开串口")
    ap.add_argument("--verbose", action="store_true")
    args = ap.parse_args()

    # ---- 离线自检：复用正式协议实现 + 测试套件的黄金向量 ----
    if args.selftest:
        from x5_protocol import crc16_ccitt
        assert crc16_ccitt(b"123456789") == 0x29B1, "CRC 标准向量失败"
        cmd = DownCmd(seq=7, flags=CMD_ENABLE, ttl_10ms=20,
                      target_left=250, target_right=-250)
        raw = build_down(seq=cmd.seq, target_left=cmd.target_left,
                         target_right=cmd.target_right,
                         flags=cmd.flags, ttl_10ms=cmd.ttl_10ms)
        assert raw.hex().upper() == "AA55130207000114FA00000006FFFFFFE3E9BB", raw.hex()
        assert parse_up(bytes.fromhex(
            "AA5539010100E80300000203640000009CFFFFFF7B0038FE15030A001400FFFF030109"
            "0000E3420000BA410000484100010200000000BDF5BB")) is not None
        print("离线自检通过：CRC / 下行黄金帧 / 上行黄金帧")
        print("完整测试请运行: python test_rdk_x5_protocol.py -v")
        sys.exit(0)

    link = Stm32Link(args.port, args.baud, cmd_period=args.period,
                     verbose=args.verbose).start()
    print(f"已打开 {args.port} @{args.baud}，下行周期 {args.period*1000:.0f}ms，Ctrl-C 退出")

    right = args.right_speed if args.right_speed is not None else args.speed
    link.set_speed(args.speed, right, enable=True)

    t0 = time.monotonic()
    try:
        while True:
            f = link.get_latest()
            if link.last_rx_time == 0.0:
                # 首帧到达前不算超时，否则每次启动都会误报
                print("\r等待首个上行帧...", end="")
            elif not link.is_alive():
                print("\n!! 上行超时：STM32 失联保护应已触发停车，检查接线/波特率")
            elif f is not None and args.verbose:
                print(f)
            elif f is not None:
                print(f"\r{f.state_name:12s} vL={f.speed_left:6d} vR={f.speed_right:6d}mm/s "
                      f"flags={','.join(f.flag_names) or '-':40s}", end="")
            if args.duration and (time.monotonic() - t0) >= args.duration:
                break
            time.sleep(0.1)
    except KeyboardInterrupt:
        print("\n中断，停车...")
    finally:
        link.brake()
        time.sleep(0.1)
        link.stop()
        print(f"\n统计: 上行帧={link.frames_ok} 解析失败={link.frames_bad} "
              f"缺帧={link.seq_gaps} 解析器错误=crc{link._parser.stat_crc_err}"
              f"/len{link._parser.stat_len_err}/type{link._parser.stat_type_err}"
              f"/tail{link._parser.stat_tail_err}")
        if link.state_changes:
            print("状态轨迹:")
            t_start = link.state_changes[0][0]
            for t, name in link.state_changes:
                print(f"  +{(t - t_start)*1000:8.1f}ms  {name}")
