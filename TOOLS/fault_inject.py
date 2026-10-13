#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
硬件在环（HIL）故障注入 / 安全验收工具

用途：把"通信与安全"从“靠看代码相信”变成“有可复现的验收证据”。
      对应"建议实施顺序"第 8 步（自动化测试）与第 9 步（实机安全验收）。

准备：
    * GD32F407VET6 已烧录新固件，USART1 调试口接 USB-TTL，可用串口助手看日志
    * X5/PC 的 TX/RX/GND 与 STM32 USART2 正确连接（RX 必须接，否则失联保护会立即停车）
    * 【车辆必须架空或脱开电机】，除非你确实要做整机试验

运行：
    python fault_inject.py --port COM7                 # 全部用例（目标速度 0，不动车）
    python fault_inject.py --port COM7 --case estop
    python fault_inject.py --port COM7 --allow-motion  # 允许非零目标（整机/架空试验）

安全约定：
    * 默认所有用例的目标速度都是 0。只有 --allow-motion 才会下发非零目标。
    * 每个用例结束时都会下发“停车 + 解除急停”，避免残留锁存状态。
    * 任何用例失败都会打印实测状态轨迹，便于定位是固件还是接线问题。
"""

import argparse
import os
import random
import sys
import time
from typing import Callable, Optional

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from x5_protocol import (              # noqa: E402
    CMD_ENABLE, CMD_CLEAR_ESTOP, CMD_CLEAR_FAULT, CMD_ESTOP_LATCH,
    CHASSIS_MAX_WHEEL_MMPS, build_down,
)
from rdk_x5_comm import Stm32Link     # noqa: E402

# 失联门限 500ms；判定给 300ms 余量
LINK_TIMEOUT_MS = 500
LINK_MARGIN_MS = 300


class Ctx:
    def __init__(self, link: Stm32Link, allow_motion: bool):
        self.link = link
        self.allow_motion = allow_motion

    # ---- 基本动作 ----
    def cmd(self, flags: int, tl: int = 0, tr: int = 0, ttl: int = 0) -> bytes:
        self.link._seq = (self.link._seq + 1) & 0xFFFF
        return build_down(seq=self.link._seq, target_left=tl, target_right=tr,
                          flags=flags, ttl_10ms=ttl)

    def send(self, flags: int, tl: int = 0, tr: int = 0, ttl: int = 0) -> None:
        self.link.send_raw(self.cmd(flags, tl, tr, ttl))

    def hold(self, seconds: float, flags: int = CMD_ENABLE,
             tl: int = 0, tr: int = 0, ttl: int = 0, period: float = 0.02) -> None:
        """在指定时间内持续按周期下发命令（保持链路存活）"""
        t_end = time.monotonic() + seconds
        while time.monotonic() < t_end:
            self.send(flags, tl, tr, ttl)
            time.sleep(period)

    def wait_state(self, name: str, timeout: float = 2.0) -> Optional[float]:
        """等待进入指定状态；返回耗时(ms)，未进入返回 None"""
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            f = self.link.get_latest()
            if f is not None and f.state_name == name:
                return (time.monotonic() - t0) * 1000.0
            self.send(CMD_ENABLE)          # 保持链路
            time.sleep(0.01)
        return None

    def latest_state(self) -> str:
        f = self.link.get_latest()
        return f.state_name if f else "(无上行帧)"

    def latest_speed(self):
        f = self.link.get_latest()
        return (f.speed_left, f.speed_right) if f else (None, None)

    def reset_to_idle(self) -> None:
        """把底盘恢复到"链路正常、已解除急停、目标 0"的干净状态"""
        self.link.pause_tx(False)
        for _ in range(20):
            self.send(CMD_CLEAR_ESTOP | CMD_CLEAR_FAULT)
            time.sleep(0.02)
        for _ in range(10):
            self.send(CMD_ENABLE)
            time.sleep(0.02)


CASES = []


def case(name: str):
    def deco(fn: Callable[[Ctx], str]):
        CASES.append((name, fn))
        return fn
    return deco


# ============================================================
#  用例
# ============================================================
@case("link")
def c_link(ctx: Ctx) -> str:
    """正常链路：应能在 1.5s 内进入 RUN，且上行序号基本连续"""
    ctx.link.seq_gaps = 0
    t = ctx.wait_state("RUN", timeout=1.5)
    if t is None:
        raise AssertionError("1.5s 内未进入 RUN，当前状态: %s" % ctx.latest_state())
    if ctx.link.seq_gaps > 0:
        raise AssertionError("上行缺帧 %d 次（链路不干净）" % ctx.link.seq_gaps)
    return "进入 RUN 耗时 %.0fms，上行无缺帧" % t


@case("crc")
def c_crc(ctx: Ctx) -> str:
    """CRC 被破坏：底盘绝不允许进入 RUN"""
    ctx.reset_to_idle()
    ctx.wait_state("RUN", timeout=1.5)
    saw_run = False
    t_end = time.monotonic() + 1.0
    while time.monotonic() < t_end:
        raw = bytearray(ctx.cmd(CMD_ENABLE))
        raw[8] ^= 0x01                      # 破坏 target_left 低位 -> CRC 不再匹配
        ctx.link.send_raw(bytes(raw))
        f = ctx.link.get_latest()
        if f is not None and f.state_name == "RUN":
            saw_run = True
            break
        time.sleep(0.02)
    if saw_run:
        raise AssertionError("坏 CRC 的使能帧被执行了（底盘进入 RUN）")
    return "1s 内持续发送坏 CRC 帧，底盘未进入 RUN（最终状态 %s）" % ctx.latest_state()


@case("half")
def c_half(ctx: Ctx) -> str:
    """半帧：不允许被当成完整帧，也不允许卡死链路"""
    ctx.reset_to_idle()
    ctx.wait_state("RUN", timeout=1.5)
    saw_run = False
    t_end = time.monotonic() + 1.0
    while time.monotonic() < t_end:
        ctx.link.send_raw(ctx.cmd(CMD_ENABLE)[:9])   # 只发前半帧
        f = ctx.link.get_latest()
        if f is not None and f.state_name == "RUN":
            saw_run = True
            break
        time.sleep(0.02)
    if saw_run:
        raise AssertionError("半帧被执行了")
    # 再发完整帧，必须能恢复（说明没有永久失步）
    t = ctx.wait_state("RUN", timeout=1.5)
    if t is None:
        raise AssertionError("半帧之后无法恢复：%s" % ctx.latest_state())
    return "半帧未被执行，且随后完整帧可恢复 RUN（%.0fms）" % t


@case("noise")
def c_noise(ctx: Ctx) -> str:
    """帧间噪声：允许丢帧，但必须能重新同步并最终 RUN"""
    rng = random.Random(0x5A5A)
    ctx.reset_to_idle()
    ctx.link.seq_gaps = 0
    t_end = time.monotonic() + 1.5
    reached = None
    while time.monotonic() < t_end:
        for _ in range(rng.randint(1, 8)):
            ctx.link.send_raw(bytes(rng.randrange(256) for _ in range(1)))
        ctx.send(CMD_ENABLE)
        f = ctx.link.get_latest()
        if f is not None and f.state_name == "RUN":
            reached = True
            break
        time.sleep(0.02)
    if not reached:
        raise AssertionError("噪声注入下未能进入 RUN：%s" % ctx.latest_state())
    if ctx.link.seq_gaps > 5:
        raise AssertionError("缺帧过多(%d)，重同步能力不足" % ctx.link.seq_gaps)
    return "噪声注入下仍能同步（缺帧 %d 次）" % ctx.link.seq_gaps


@case("burst")
def c_burst(ctx: Ctx) -> str:
    """突发连续帧：不应导致解析错误或状态异常"""
    ctx.reset_to_idle()
    ctx.wait_state("RUN", timeout=1.5)
    for _ in range(100):
        ctx.send(CMD_ENABLE)                # 背靠背发，不等周期
    time.sleep(0.3)
    f = ctx.link.get_latest()
    if f is None or f.state_name != "RUN":
        raise AssertionError("突发帧后状态异常: %s" % ctx.latest_state())
    if ctx.link._parser.stat_crc_err or ctx.link._parser.stat_tail_err:
        raise AssertionError("突发帧引发解析错误 crc=%d tail=%d" %
                             (ctx.link._parser.stat_crc_err, ctx.link._parser.stat_tail_err))
    return "100 帧突发无解析错误，状态保持 RUN"


@case("enableoff")
def c_enableoff(ctx: Ctx) -> str:
    """flags 使能位清零：必须进入 DISABLED（软停车）"""
    ctx.reset_to_idle()
    ctx.wait_state("RUN", timeout=1.5)
    t = ctx.wait_state("DISABLED", timeout=1.0)
    if t is None:
        # wait_state 会持续发 CMD_ENABLE，这里要显式发 flags=0
        t_end = time.monotonic() + 1.0
        while time.monotonic() < t_end:
            ctx.send(0)                      # flags = 0
            f = ctx.link.get_latest()
            if f is not None and f.state_name == "DISABLED":
                t = 1.0
                break
            time.sleep(0.02)
    if t is None:
        raise AssertionError("flags=0 后未进入 DISABLED: %s" % ctx.latest_state())
    return "flags=0 -> DISABLED 生效"


@case("cmdttl")
def c_cmdttl(ctx: Ctx) -> str:
    """命令有效期：ttl 很短的命令在发送间隙必须失效为 DISABLED"""
    ctx.reset_to_idle()
    ctx.wait_state("RUN", timeout=1.5)
    seen_disabled = False
    t_end = time.monotonic() + 1.5
    while time.monotonic() < t_end:
        ctx.send(CMD_ENABLE, ttl=5)         # 50ms 有效期
        time.sleep(0.12)                    # 发送间隔远大于有效期
        f = ctx.link.get_latest()
        if f is not None and f.state_name == "DISABLED":
            seen_disabled = True
            break
    if not seen_disabled:
        raise AssertionError("命令超期未生效（ttl=50ms，间隔 120ms）")
    return "命令有效期生效（超期 -> DISABLED）"


@case("estop")
def c_estop(ctx: Ctx) -> str:
    """急停锁存：锁存后即使持续发送使能也必须保持 ESTOP，需显式解除"""
    ctx.reset_to_idle()
    ctx.wait_state("RUN", timeout=1.5)

    # 1) 请求锁存
    ctx.send(CMD_ESTOP_LATCH)
    t = ctx.wait_state("ESTOP", timeout=1.0)
    if t is None:
        raise AssertionError("ESTOP_LATCH 未生效: %s" % ctx.latest_state())

    # 2) 持续发使能（不带解除位）：必须仍然是 ESTOP
    t_end = time.monotonic() + 0.6
    while time.monotonic() < t_end:
        ctx.send(CMD_ENABLE)
        f = ctx.link.get_latest()
        if f is not None and f.state_name == "RUN":
            raise AssertionError("急停被普通使能帧绕过了")
        time.sleep(0.02)

    # 3) 显式解除
    ok = False
    t_end = time.monotonic() + 1.5
    while time.monotonic() < t_end:
        ctx.send(CMD_ENABLE | CMD_CLEAR_ESTOP)
        f = ctx.link.get_latest()
        if f is not None and f.state_name == "RUN":
            ok = True
            break
        time.sleep(0.02)
    if not ok:
        raise AssertionError("CLEAR_ESTOP 后未恢复 RUN: %s" % ctx.latest_state())
    return "锁存生效(%.0fms)、普通使能不能绕过、显式解除后恢复" % t


@case("linkloss")
def c_linkloss(ctx: Ctx) -> str:
    """失联保护：停止下行后必须在 ~500ms 内进入 LINK_LOST 且速度归零"""
    ctx.reset_to_idle()
    ctx.wait_state("RUN", timeout=1.5)

    ctx.link.pause_tx(True)                 # 停止一切下行
    t0 = time.monotonic()
    deadline = t0 + (LINK_TIMEOUT_MS + LINK_MARGIN_MS) / 1000.0
    lost_at = None
    while time.monotonic() < deadline:
        f = ctx.link.get_latest()
        if f is not None and f.state_name in ("LINK_LOST", "BOOT"):
            lost_at = (time.monotonic() - t0) * 1000.0
            break
        time.sleep(0.005)
    ctx.link.pause_tx(False)

    if lost_at is None:
        raise AssertionError("停止下行 %.0fms 后仍未判失联（当前 %s）" %
                             ((LINK_TIMEOUT_MS + LINK_MARGIN_MS), ctx.latest_state()))

    # 停止下行后速度必须快速衰减到 0（目标已归零 + 安全停车）
    time.sleep(0.5)
    vl, vr = ctx.latest_speed()
    if vl is None or abs(vl) > 50 or abs(vr) > 50:
        raise AssertionError("失联后轮速未归零: L=%s R=%s mm/s" % (vl, vr))
    return "失联判定耗时 %.0fms（门限 %dms），轮速已归零" % (lost_at, LINK_TIMEOUT_MS)


@case("overspeed")
def c_overspeed(ctx: Ctx) -> str:
    """超速指令：固件必须裁剪，实测量不得超过底盘上限（需 --allow-motion）"""
    if not ctx.allow_motion:
        return "跳过（未加 --allow-motion；本用例会下发非零目标）"
    ctx.reset_to_idle()
    ctx.wait_state("RUN", timeout=1.5)

    limit = CHASSIS_MAX_WHEEL_MMPS
    vmax = 0
    t_end = time.monotonic() + 2.0
    while time.monotonic() < t_end:
        ctx.send(CMD_ENABLE, tl=1_000_000, tr=1_000_000)   # 远超上限
        vl, vr = ctx.latest_speed()
        if vl is not None:
            vmax = max(vmax, abs(vl), abs(vr))
        time.sleep(0.02)

    # 停车
    for _ in range(30):
        ctx.send(CMD_ENABLE, tl=0, tr=0)
        time.sleep(0.02)

    if vmax > int(limit * 1.3):
        raise AssertionError("实测轮速 %d mm/s 超过上限 %d mm/s 的 1.3 倍" % (vmax, limit))
    return "超速指令被限幅：实测峰值 %d mm/s（上限 %d）" % (vmax, limit)


@case("replay")
def c_replay(ctx: Ctx) -> str:
    """重放旧序号命令：不得被重复执行（序号单调检查）"""
    ctx.reset_to_idle()
    ctx.wait_state("RUN", timeout=1.5)

    # 保存一个"解除急停"帧，稍后重放：此处用 ESTOP_LATCH 做对照更有意义
    latch = ctx.cmd(CMD_ESTOP_LATCH)
    ctx.link.send_raw(latch)
    time.sleep(0.3)
    if ctx.latest_state() != "ESTOP":
        raise AssertionError("锁存命令未生效，无法验证重放: %s" % ctx.latest_state())

    # 先解除
    clear = ctx.cmd(CMD_ENABLE | CMD_CLEAR_ESTOP)
    for _ in range(3):
        ctx.link.send_raw(clear)
        time.sleep(0.05)
        f = ctx.link.get_latest()
        if f is not None and f.state_name == "RUN":
            break
    if ctx.latest_state() != "RUN":
        raise AssertionError("解除急停失败: %s" % ctx.latest_state())

    # 重放那条 latch（同一个 seq，且小于当前 seq）-> 必须被忽略
    for _ in range(10):
        ctx.link.send_raw(latch)
        time.sleep(0.02)
    time.sleep(0.2)
    if ctx.latest_state() == "ESTOP":
        raise AssertionError("重放的旧序号命令被执行了（序号检查失效）")
    return "旧序号命令重放被忽略，状态保持 %s" % ctx.latest_state()


# ============================================================
#  主流程
# ============================================================
def main() -> int:
    ap = argparse.ArgumentParser(description="STM32 底盘通信与安全故障注入测试")
    ap.add_argument("--port", required=True, help="串口设备，如 COM7 或 /dev/ttyS3")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--case", default="all",
                    help="用例名（%s）或 all" % ",".join(n for n, _ in CASES))
    ap.add_argument("--allow-motion", action="store_true",
                    help="允许下发非零目标（车辆必须架空/脱开电机！）")
    ap.add_argument("--list", action="store_true", help="列出所有用例")
    args = ap.parse_args()

    if args.list:
        for name, fn in CASES:
            print("%-12s %s" % (name, (fn.__doc__ or "").strip().splitlines()[0]))
        return 0

    selected = [(n, f) for n, f in CASES if args.case in ("all", n)]
    if not selected:
        print("未知用例: %s" % args.case)
        return 2

    if args.allow_motion:
        print("!! --allow-motion 已启用：将下发非零目标速度，请确认车轮已架空/电机已脱开")
        print("!! 3 秒后开始，Ctrl-C 可中止")
        time.sleep(3.0)

    link = Stm32Link(args.port, args.baud, cmd_period=0.02, verbose=False).start()
    ctx = Ctx(link, args.allow_motion)

    # 等第一帧上行，确认接线与波特率
    t0 = time.monotonic()
    while link.get_latest() is None and time.monotonic() - t0 < 3.0:
        time.sleep(0.05)
    if link.get_latest() is None:
        print("!! 3s 内没有收到任何上行帧：检查 STM32 是否在跑、TX/RX 是否接反、波特率")
        link.stop()
        return 2
    print("链路已建立，开始用例：%s\n" % ", ".join(n for n, _ in selected))

    results = []
    try:
        for name, fn in selected:
            print("=== %-12s %s" % (name, (fn.__doc__ or "").strip().splitlines()[0]))
            t0 = time.monotonic()
            try:
                detail = fn(ctx)
                ok = True
            except AssertionError as e:
                detail = str(e)
                ok = False
            except Exception as e:                       # noqa: BLE001
                detail = "异常: %r" % (e,)
                ok = False
            dt = (time.monotonic() - t0) * 1000.0
            results.append((name, ok, detail, dt))
            print("    %s  %s  (%.0fms)\n" % ("PASS" if ok else "FAIL", detail, dt))
            # 每个用例后清理，避免状态互串
            try:
                ctx.reset_to_idle()
            except Exception:                            # noqa: BLE001
                pass
    except KeyboardInterrupt:
        print("\n用户中断")
    finally:
        # 收尾：停车 + 解除急停/故障
        try:
            for _ in range(20):
                ctx.send(CMD_CLEAR_ESTOP | CMD_CLEAR_FAULT)
                time.sleep(0.02)
            for _ in range(10):
                ctx.send(0)                              # flags=0 软停车
                time.sleep(0.02)
        except Exception:                                # noqa: BLE001
            pass
        link.stop()

    passed = sum(1 for _, ok, _, _ in results if ok)
    print("=" * 60)
    print("结果: %d/%d 通过" % (passed, len(results)))
    for name, ok, detail, dt in results:
        print("  %-12s %s  %s" % (name, "PASS" if ok else "FAIL", detail))
    return 0 if passed == len(results) else 1


if __name__ == "__main__":
    sys.exit(main())
