# RDK X5 侧驱动开发指南（Python + ROS2 / rclpy）

> 面向对象：**要在 RDK X5 上写底盘驱动的人**。
> 本文不是协议规范（那是 `TOOLS/PROTOCOL.md`），而是「照着做就能不踩坑地把驱动写出来」的作业手册。
>
> 权威定义（改字段必须同步这三处）：
> | 位置 | 内容 |
> |---|---|
> | `SYSTEM/comm/comm_protocol.h` | 帧格式 / CRC / 解析状态机 / 常量（平台无关） |
> | `SYSTEM/comm/comm.h` | 传输层（DMA 收 + 中断发）、统计口径 |
> | `TOOLS/x5_protocol.py` | 上位机实现（**X5 驱动直接用这个，不要重写编解码**） |
>
> `python TOOLS/test_rdk_x5_protocol.py -v`（34 项）会交叉比对以上三处，任何漂移立刻失败。

---

## 0. TL;DR —— 驱动只要做对 6 件事

1. 打开串口 **115200 8N1**，共地。
2. 用 `FrameStreamParser("up")` 收字节流 → `parse_up()` 出帧。
3. **每 20ms 必发一帧下行**，`seq` 严格递增（否则固件判失联 / 拒收重放）。
4. 判断「车能不能动」看 **`state == RUN`**，不是「我发了使能」。
5. 收到任何非 `RUN` 状态 → 立刻停止下发非零速度。
6. 退出前先 `brake()` 再关串口。

其余全部细节见下文。

---

## 1. 物理层与设备节点

| 项 | 值 |
|---|---|
| 接口 | USART2，`PA2 = GD32 TX → X5 RX`，`PA3 = GD32 RX ← X5 TX` |
| 电气 | TTL 3.3V，**必须共地**；线不宜过长、远离动力线（长线/强干扰需考虑 RS-485 或隔离） |
| 参数 | **115200 8N1，无流控** |
| 上行 | 100 Hz，60 字节/帧 ≈ 6.0 kB/s |
| 下行 | 建议 20~50 Hz，19 字节/帧 |
| 带宽占用 | 115200 8N1 容量 11.52 kB/s，实际占用 **约 50~58%** |

### RDK X5 上确认设备节点

```bash
# USB 转串口（最省事，推荐先用这条打通）
ls -l /dev/serial/by-id/
dmesg | grep -i tty | tail -20          # 常见 /dev/ttyUSB0

# 40pin 排针 UART（需先在系统配置里使能，按 D-Robotics 官方文档操作）
ls -l /dev/ttyS*
```
> 设备名**以实测为准**，不要照抄。40pin UART 一般需要先在系统的外设配置工具里打开对应功能。

### 串口权限（否则 `Permission denied`）

```bash
sudo usermod -aG dialout $USER      # 之后需重新登录
# 或临时：sudo chmod 666 /dev/ttyUSB0
```
长期固定设备名建议加 udev 规则（按 USB serial 绑定到 `/dev/stm32_chassis`）。

---

## 2. 协议速查（写代码时的对照表）

```
AA 55 | len | type | payload... | crc16(LE) | BB
```
- `len` = 整帧字节数
- `crc16` = CRC-16/CCITT-FALSE（poly 0x1021 / init 0xFFFF / 不反转 / 无末异或）
  范围 = `frame[2 : len-3]`
- 多字节**小端**

### 2.1 上行 0x01（STM32 → X5，60 字节，100 Hz）

| off | size | 字段 | 类型 | 说明 / X5 侧用法 |
|----:|----:|------|------|------|
| 4 | 2 | `seq` | u16 | 每帧 +1、回绕 → **用来查丢帧** |
| 6 | 4 | `t_ms` | u32 | 固件运行毫秒，单调递增，**不会 65.5s 回绕** |
| 10 | 1 | `state` | u8 | **先看这个**，见 §3.1 |
| 11 | 1 | `flags` | u8 | 细分原因，见 §3.2 |
| 12 | 4 | `speed_left` | i32 | 左轮**实际**轮速 mm/s |
| 16 | 4 | `speed_right` | i32 | 右轮实际轮速 mm/s |
| 20 | 2 | `yaw` | i16 | 0.01° |
| 22 | 2 | `pitch` | i16 | 0.01° |
| 24 | 2 | `roll` | i16 | 0.01° |
| 26 | 2 | `us_left` | u16 | cm，`0xFFFF` = 无效/超量程/无回波 |
| 28 | 2 | `us_center` | u16 | cm |
| 30 | 2 | `us_right` | u16 | cm |
| 32 | 1 | `us_age` | u8 | **数据年龄** ×10ms，`0xFF` = 从未更新 |
| 33 | 1 | `gps_fix` | u8 | 0=无效 1=单点 2=差分 |
| 34 | 1 | `gps_sat` | u8 | 卫星数 |
| 35 | 4 | `longitude` | f32 | 度 |
| 39 | 4 | `latitude` | f32 | 度 |
| 43 | 4 | `altitude` | f32 | 米 |
| 47 | 1 | `fault_code` | u8 | 见 §3.4 |
| 48 | 1 | `reset_reason` | u8 | 见 §3.5 |
| 49 | 1 | `imu_age` | u8 | IMU 数据年龄 ×10ms，`0xFF` = 从未更新 |
| 50 | 2 | `rx_err_cnt` | u16 | **固件侧**下行解析错误累计 |
| 52 | 2 | `tx_drop_cnt` | u16 | 固件侧上行整帧丢弃数（带宽不够时增长） |
| 54 | 2 | `batt_mv` | u16 | 电池电压 mV，0 = 采样未就绪 |
| 56 | 1 | `batt_pct` | u8 | 电量 0~100，`0xFF` = 未知 |
| 57 | 2 | `crc16` | — | 范围 `[2:57]` |
| 59 | 1 | `tail` | — | `0xBB` |

> `rx_err_cnt` 是**固件**统计：它增长说明**你发出去的帧有问题**（CRC/长度/帧尾）。
> `tx_drop_cnt` 增长说明下行太密或上行拥塞。
> 这两个是你调驱动的第一手反馈，务必打进 ROS2 诊断或日志。

### 2.2 下行 0x02（X5 → STM32，19 字节）

| off | size | 字段 | 类型 | 说明 |
|----:|----:|------|------|------|
| 4 | 2 | `seq` | u16 | **必须单调递增**（有符号 16 位回绕语义） |
| 6 | 1 | `flags` | u8 | 见 §3.3 |
| 7 | 1 | `ttl_10ms` | u8 | 0 = 用固件默认 200ms；夹在 [5,100] |
| 8 | 4 | `target_left` | i32 | 目标轮速 mm/s |
| 12 | 4 | `target_right` | i32 | 目标轮速 mm/s |
| 16 | 2 | `crc16` | — | 范围 `[2:16]` |
| 18 | 1 | `tail` | — | `0xBB` |

**下限速（固件侧强制执行，上位机不要依赖它当限速器）**：

```
|原始值| > 2000 mm/s  → 先夹到 ±2000
再限幅到 CHASSIS_MAX_WHEEL_MMPS = 300 mm/s
再有斜坡 加速 500 mm/s² / 减速 1000 mm/s²
再有反向保护（车轮还在转时不反向驱动）
再有原地转向限速（左右目标反向时等比缩放到 CHASSIS_PIVOT_SCALE%，默认 50%）
```

---

## 3. 状态与位定义

### 3.1 底盘状态 `state`

| 值 | 名称 | 含义 | 会动? | X5 侧该怎么办 |
|---:|------|------|:---:|---|
| 0 | `BOOT` | 上电后尚未收到任何合法下行帧 | 否 | 开始周期发帧即可离开 |
| 1 | `DISABLED` | 已收到命令但未使能 / 命令超期 | 否 | 若想动，检查 flags bit0 发了没 |
| 2 | `RUN` | 正常受控运行 | **是** | 唯一可以认为"在动"的状态 |
| 3 | `LINK_LOST` | 下行超时（>500ms 无合法帧） | 否 | **你在丢帧**，检查发送线程是否卡死 |
| 4 | `ESTOP` | 急停已锁存 | 否 | 确认安全后发 `CLEAR_ESTOP` |
| 5 | `OBSTACLE` | 近障碍强制停车（自动恢复） | 否 | 等它自己恢复，或后退 |
| 6 | `SENSOR_FAULT` | 必需传感器采样停滞 | 否 | 查超声接线（是"轮次不推进"，不是"无回波"） |
| 7 | `FAULT` | 内部故障已锁存（异常/看门狗复位） | 否 | 读 `fault_code`，必要时 `CLEAR_FAULT` |

优先级：`FAULT > ESTOP > OBSTACLE > SENSOR_FAULT > LINK_LOST > DISABLED > RUN`。

**只有 `state == RUN` 才输出 PWM**；其他状态是 `Wheel_SafeStop()`（关 PWM + 清方向脚 + 清 PID 积分），
**不是「把目标写成 0」**。

### 3.2 上行 `flags`

| 位 | 名称 | 含义 |
|---|---|---|
| 0x01 | `LINK_OK` | 下行链路在超时窗口内 |
| 0x02 | `MOTION_EN` | 允许运动（等价于 `state == RUN`） |
| 0x04 | `ESTOP` | 急停已锁存 |
| 0x08 | `OBSTACLE` | 近障碍停车中 |
| 0x10 | `IMU_STALE` | IMU 数据过期 |
| 0x20 | `US_STALE` | 超声采样停滞（**≠ 无回波**） |
| 0x40 | `FAULT` | 内部故障已锁存 |
| 0x80 | `CMD_EXPIRED` | 当前无有效在期命令 |

### 3.3 下行 `flags`

| 位 | 名称 | 含义 | 备注 |
|---|---|---|---|
| 0x01 | `ENABLE` | 使能运动 | 清零 → `DISABLED`（软停车，**可自动恢复**） |
| 0x02 | `CLEAR_ESTOP` | 解除急停锁存 | 确认现场安全后再发 |
| 0x04 | `CLEAR_FAULT` | 清除锁存故障 | 需 seq 递增，防重放 |
| 0x08 | `ESTOP_LATCH` | 请求急停**锁存** | 必须用 `CLEAR_ESTOP` 解除 |

> 建议：`ENABLE` 每帧都带；`CLEAR_ESTOP` / `CLEAR_FAULT` / `ESTOP_LATCH` 作为**一次性命令**，
> 发一帧后清除（`rdk_x5_comm.py` 的 `Stm32Link` 就是这么做的）。

### 3.4 故障码 `fault_code`

`0=NONE 1=NMI 2=HARDFAULT 3=MEMMANAGE 4=BUSFAULT 5=USAGEFAULT 6=STACK 7=ASSERT 8=IWDG_RESET 9=LOOP_STALL 10=SENSOR_LOST`

其中 **1~8 属于阻塞类**：上电若发现上次记录了这类故障，底盘直接锁存 `FAULT` 并禁止运动，
必须显式发 `CLEAR_FAULT`（或调试口按 `R`）。

### 3.5 复位原因 `reset_reason`

`0=UNKNOWN 1=POR 2=SOFTWARE 3=IWDG 4=WWDG 5=LOWPOWER`（存 RTC 后备寄存器，掉电不丢）

> 看到 `3=IWDG` + `fault_code=8` 说明**固件被看门狗复位过**，通常意味着上次运行有卡死 ——
> 这是排查固件问题的关键线索，建议在 ROS2 侧捕获并打日志。

---

## 4. 直接用现成的 Python 库（不要重写编解码）

`TOOLS/x5_protocol.py` **零第三方依赖**（只用 `struct`），可直接拷进 ROS2 包里当模块用。

### 4.1 `x5_protocol.py` API

```python
from x5_protocol import (
    build_down, parse_up, parse_down, build_up,
    FrameStreamParser, seq_is_newer,
    UpFrame, DownCmd,
    CMD_ENABLE, CMD_CLEAR_ESTOP, CMD_CLEAR_FAULT, CMD_ESTOP_LATCH,
    STATE_NAMES, FLAG_NAMES, FAULT_NAMES, RESET_REASON_NAMES,
    US_INVALID, UP_LEN, DOWN_LEN, LINK_TIMEOUT_MS,
    CHASSIS_MAX_WHEEL_MMPS, CHASSIS_MAX_CMD_MMPS,
    CMD_TTL_DEFAULT_10MS, CMD_TTL_MIN_10MS, CMD_TTL_MAX_10MS,
)
```

| 函数 | 说明 |
|---|---|
| `build_down(seq, target_left=0, target_right=0, flags=0, ttl_10ms=0) -> bytes` | 构造 19 字节下行帧 |
| `parse_up(raw) -> UpFrame \| None` | 解析 60 字节上行帧，任何校验失败返回 `None` |
| `parse_down(raw) -> DownCmd \| None` | 解析下行帧（回环/自测用） |
| `FrameStreamParser("up")` | 字节流增量解析器，**与固件同一状态机**；`.feed(chunk)` 返回合法帧列表；`.mid_frame` 判断是否半帧；统计字段 `stat_ok/stat_crc_err/stat_len_err/stat_type_err/stat_tail_err` |
| `seq_is_newer(last, seq) -> bool` | 与固件 `CommSeq_IsNewer()` 一致的 16 位回绕比较 |

`UpFrame` 字段：`seq, t_ms, state, flags, speed_left, speed_right, yaw, pitch, roll,
us_left, us_center, us_right, us_age_10ms, gps_fix, gps_sat, longitude, latitude, altitude,
fault_code, reset_reason, imu_age_10ms, rx_err_cnt, tx_drop_cnt,
batt_mv, batt_pct`
属性：`.state_name` `.flag_names` `.us_age_ms`（`None`=从未更新） `.imu_age_ms` `.motion_allowed`

### 4.2 `rdk_x5_comm.py` 的 `Stm32Link`（现成的收发线程）

```python
link = Stm32Link("/dev/ttyUSB0", 115200, cmd_period=0.02, verbose=False).start()

link.set_speed(200, 200)          # enable=True，立即下发一次
link.brake()                      # 软停车（保留链路，可自动恢复）
link.estop()                      # 急停【锁存】
link.clear_estop(); link.clear_fault()

f = link.get_latest()             # 非阻塞取最新快照，可能为 None
link.is_alive()                   # 默认按 500ms 门限
link.wait_state("RUN", timeout=2.0)

link.frames_ok, link.frames_bad, link.seq_gaps, link.state_changes
link.pause_tx(True)               # 失联测试
link.send_raw(bytes)              # 注入坏帧
```

> **注意**：`Stm32Link` 用**一个**线程同时做收和周期发。对 ROS2 来说够用，
> 但如果你要接 `MultiThreadedExecutor` + 高频 `cmd_vel`，建议按 §5 拆成"收线程 + ROS timer 发"。

---

## 5. ROS2 (rclpy) 集成建议

### 5.1 节点划分

```
                        ┌───────────────────────────────────────┐
                        │  chassis_driver 节点 (rclpy)          │
  /cmd_vel  ───────────►│  差速换算 → 限幅 → seq++ → 20ms 周期发 │───► USART2 → STM32
                        │                                       │
  /chassis/telemetry ◄──│  Rx 线程: feed() → parse_up()          │◄─── USART2 ← STM32
  /odom, /imu/data  ◄───│  → 状态检查 → 发布                     │
  /gps/fix              │                                       │
  /ultrasonic/*         │  看门狗: 自身下行线程 + 上行超时监控    │
                        └───────────────────────────────────────┘
  /chassis/estop (srv)  ──► link.estop() / clear_estop()
  /chassis/clear_fault  ──► link.clear_fault()
```

| 方向 | 话题/服务 | 类型建议 | 来源字段 |
|---|---|---|---|
| pub | `/chassis/telemetry` | 自定义 msg（全字段） | 整帧 |
| pub | `/odom` | `nav_msgs/Odometry` | `speed_left/right` 积分 |
| pub | `/imu/data` | `sensor_msgs/Imu` | `yaw/pitch/roll`（**只有姿态，无角速度**） |
| pub | `/gps/fix` | `sensor_msgs/NavSatFix` | `longitude/latitude/altitude/gps_fix/gps_sat` |
| pub | `/ultrasonic/left\|center\|right` | `sensor_msgs/Range` | `us_*`（`0xFFFF` → 不上报或上报 `NaN`） |
| pub | `/chassis/state` | `std_msgs/String` 或自定义 | `state_name` + `flag_names` |
| pub | `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | `rx_err_cnt/tx_drop_cnt/fault_code/us_age/imu_age` |
| sub | `/cmd_vel` | `geometry_msgs/Twist` | → 左右轮 mm/s |
| srv | `/chassis/estop` | `std_srvs/SetBool` | `True`=锁存急停 / `False`=解除 |
| srv | `/chassis/clear_fault` | `std_srvs/Trigger` | → `CLEAR_FAULT` |

### 5.2 差速换算（`Twist` → 左右轮 mm/s）

设**轮距（左右轮中心距）** `L_mm`，`v` = `twist.linear.x`(m/s) → mm/s，`ω` = `twist.angular.z`(rad/s)：

$$
v_{\text{left}} = v_{\text{mm/s}} - \omega\cdot\frac{L_{\text{mm}}}{2},\qquad
v_{\text{right}} = v_{\text{mm/s}} + \omega\cdot\frac{L_{\text{mm}}}{2}
$$

然后**自己在上位机侧也限幅**（不要指望固件裁剪来当限速器）：

```python
def clamp(x, lo, hi): return max(lo, min(hi, x))
vL = clamp(vL, -CHASSIS_MAX_WHEEL_MMPS, CHASSIS_MAX_WHEEL_MMPS)
vR = clamp(vR, -CHASSIS_MAX_WHEEL_MMPS, CHASSIS_MAX_WHEEL_MMPS)
```

> ✅ car_v3：中心距 `L_mm = 324`（左右履带中心线）、驱动齿盘分度圆直径 100.46mm（已填入固件 `WHEEL_DIAMETER_MM`）。
> 履带外廓长 391.2mm（比值越大侧滑越严重）→ ①`track_mm` 换算用 324，
> 但②**里程计必须再加滑移系数**（见 §5.3）；③最高角速度按理论 `2v/L` 算是 3.0 rad/s，实际会明显偏小，要实标。

### 5.3 里程计（`/odom`）

上行只给**轮速(mm/s)**，没有累计计数，所以只能积分：

```python
# 履带转向靠侧滑，实际偏转角远小于理论值，必须用实测滑移系数修正：
K_SLIP = 0.75          # 实测标定：原地转半圈，K_SLIP *= 理论角度/实测角度（先 0.75 试）

dt = (now - last).nanoseconds / 1e9
ds = 0.5 * (vL + vR) * 1e-3 * dt               # mm/s → m/s → 米
dtheta = K_SLIP * (vR - vL) * 1e-3 * dt / (L_mm * 1e-3)
```
> 本车中心距 324mm / 履带外廓长 391.2mm，`K_SLIP` 需按实车重新标定（旧车参考 0.6~0.8），
> 别拿 1.0 当起点——那会让每次转弯都"转过头"。
速度用两帧间 `dt`（**用 `time.monotonic()` 或 ROS 时间，不要用上行 `t_ms`**，`t_ms` 只有 ms 分辨率）。
用 `nav_msgs/Odometry` 时记得填 `header.frame_id="odom"`、`child_frame_id="base_link"`，
并发布 `odom → base_link` 的 TF（或用 `robot_localization`）。

### 5.4 节点骨架（草图）

```python
import rclpy, threading, time
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_srvs.srv import SetBool, Trigger

from x5_protocol import (build_down, parse_up, FrameStreamParser, seq_is_newer,
                         CMD_ENABLE, CMD_CLEAR_ESTOP, CMD_CLEAR_FAULT,
                         CMD_ESTOP_LATCH, CHASSIS_MAX_WHEEL_MMPS, LINK_TIMEOUT_MS)
import serial, struct

class ChassisDriver(Node):
    def __init__(self):
        super().__init__("chassis_driver")
        self.declare_parameter("port", "/dev/ttyUSB0")
        self.declare_parameter("baud", 115200)
        self.declare_parameter("track_mm", 324.0)      # car_v3：左右履带中心线距离
        self.declare_parameter("slip", 0.75)           # 里程计转向滑移系数（实测标定）
        self.declare_parameter("cmd_period_ms", 20)

        self.ser = serial.Serial(self.get_parameter("port").value,
                                 self.get_parameter("baud").value, timeout=0.05)
        self.parser = FrameStreamParser("up")

        self._lock = threading.Lock()
        self._vL = self._vR = 0
        self._enable = False
        self._seq = 0
        self._extra = 0                 # 一次性命令位
        self._last_rx = 0.0
        self._last_seq = None

        self.pub_odom = self.create_publisher(Odometry, "odom", 10)
        self.create_subscription(Twist, "cmd_vel", self.on_cmd, 10)
        self.create_service(SetBool, "chassis/estop", self.on_estop)
        self.create_service(Trigger, "chassis/clear_fault", self.on_clear)

        # 收线程：绝不能阻塞 executor
        self._running = True
        threading.Thread(target=self._rx_loop, daemon=True).start()

        # 发：ROS timer，周期必须 << 500ms
        period = self.get_parameter("cmd_period_ms").value / 1000.0
        self.create_timer(period, self._tx_tick)
        self.create_timer(0.5, self._health_tick)
        self.get_logger().info("chassis_driver started")

    # ---------- 收 ----------
    def _rx_loop(self):
        while self._running:
            try:
                chunk = self.ser.read(256)
            except serial.SerialException:
                break
            if not chunk:
                continue
            for raw in self.parser.feed(chunk):
                f = parse_up(raw)
                if f is None:
                    continue
                # 丢帧检测：丢帧 ≠ 通信正常
                if self._last_seq is not None and f.seq != ((self._last_seq + 1) & 0xFFFF):
                    self.get_logger().warn(f"uplink seq gap: expect {self._last_seq+1} got {f.seq}")
                self._last_seq = f.seq
                self._last_rx = time.monotonic()
                # ★ 只在 RUN 才认为在动；非 RUN 立刻撤销速度意图
                if not f.motion_allowed:
                    with self._lock:
                        self._vL = self._vR = 0
                self.publish(f)

    # ---------- 发 ----------
    def _tx_tick(self):
        with self._lock:
            vl, vr, en, extra = self._vL, self._vR, self._enable, self._extra
            self._extra = 0
            self._seq = (self._seq + 1) & 0xFFFF
            seq = self._seq
        if not self._link_ok():
            vl = vr = 0                       # 上行断了自己先停
        flags = (CMD_ENABLE if en else 0) | extra
        try:
            self.ser.write(build_down(seq=seq, target_left=vl, target_right=vr,
                                      flags=flags, ttl_10ms=0))
        except serial.SerialException as e:
            self.get_logger().error(f"tx failed: {e}")

    def _link_ok(self):
        return self._last_rx and (time.monotonic() - self._last_rx) < LINK_TIMEOUT_MS / 1000.0

    def _health_tick(self):
        if not self._link_ok():
            self.get_logger().error("uplink timeout: STM32 should be in LINK_LOST")

    def on_cmd(self, msg: Twist):
        L = self.get_parameter("track_mm").value
        v, w = msg.linear.x * 1000.0, msg.angular.z
        vl, vr = int(v - w * L / 2), int(v + w * L / 2)
        c = CHASSIS_MAX_WHEEL_MMPS
        with self._lock:
            self._vL, self._vR = max(-c, min(c, vl)), max(-c, min(c, vr))
            self._enable = True

    def on_estop(self, req, resp):
        with self._lock:
            self._extra |= CMD_ESTOP_LATCH if req.data else CMD_CLEAR_ESTOP
            if req.data:
                self._vL = self._vR = 0
            self._enable = not req.data
        resp.success = True
        return resp

    def on_clear(self, req, resp):
        with self._lock:
            self._extra |= CMD_CLEAR_FAULT
        resp.success = True
        return resp

    def publish(self, f): ...   # 填 odom / imu / gps / range / diagnostics
    def destroy_node(self):
        self._running = False
        self.ser.write(build_down(seq=(self._seq := (self._seq + 1) & 0xFFFF),
                                  flags=0, ttl_10ms=0))   # 软停车
        time.sleep(0.05)
        self.ser.close()
        super().destroy_node()
```

> 用 `MultiThreadedExecutor` 时，串口 `read()` 已放在独立线程而**不占用回调线程**，
> 所以不会把 `cmd_vel` 回调卡住 —— 这是这套结构的关键点。

### 5.5 电池监视（`/battery_state` + `/diagnostics`）

`UpFrame` 已解出 `batt_mv` / `batt_pct`，另有 `batt_voltage_v`、`batt_percent`、
`batt_text` 三个便捷属性。发标准话题即可，不要自造消息：

```python
from sensor_msgs.msg import BatteryState

def publish_battery(self, f, stamp):
    msg = BatteryState()
    msg.header.stamp = stamp
    msg.header.frame_id = 'base_link'
    v, p = f.batt_voltage_v, f.batt_percent      # None = 未就绪 / 未知
    msg.present = v is not None                  # batt_mv == 0 时为 False
    msg.voltage = float('nan') if v is None else v
    msg.percentage = float('nan') if p is None else p / 100.0
    msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
    msg.power_supply_health = (BatteryState.POWER_SUPPLY_HEALTH_GOOD
                               if msg.present else BatteryState.POWER_SUPPLY_HEALTH_UNKNOWN)
    self.pub_batt.publish(msg)
```

不建议做到 100Hz：电池是秒级物理量，1Hz 足够，还省 DDS 序列化开销。

`/diagnostics` 里同时给 `batt_mv`（原始 mV）、`batt_v`（V）、`batt_pct`（%），
便于 `rqt_robot_monitor` 与 `ros2 topic echo` 直接读。

> ⚠ 三个前提：`BATT_VDIV_RATIO` 与实际分压电阻一致、`BATT_EMPTY_MV/FULL_MV`
> 与实际电池匹配、满电时分压后不超过 ADC 的 3.3V 量程。任一项不对，电压可能
> 正确但百分比恒 0/100%。

GPS 电源（PA15 `GPSON_OFF`）由固件启动时固定使能，协议**没有**开关命令，也
不上报该引脚状态；判断 GPS 是否工作请看 `gps_fix` / `gps_sat`，不要试图从
遥测帧里找电源位。

---

## 6. ✅ X5 侧必须自己实现的保护（清单）

固件有保护，但**上位机不能只依赖固件**：

| # | 项 | 为什么 |
|---|---|---|
| 1 | **下行心跳永不停** | 你的发送线程卡死 → 固件 500ms 判失联 → 停车。对安全是好事，但会让"车莫名其妙停"难查。发不出去要有告警 |
| 2 | **上行超时监控** | 上行断了说明串口/线/固件有问题。此时应主动把目标清零并告警（上面的 `_link_ok()`） |
| 3 | **`state != RUN` 就撤速度意图** | 否则一旦恢复 `RUN`，会拿**旧的**目标突然冲出去 |
| 4 | **自身限幅** | 别把限速当固件的责任；上位机限幅才能保证行为可预期 |
| 5 | **`rx_err_cnt` / `tx_drop_cnt` 监控** | 这两个直接告诉你"我发的帧固件收不下/解不出" |
| 6 | **退出时刹车** | 节点退出/崩溃前发软停车帧；否则固件要等 500ms 才停 |
| 7 | **seq 单调** | 不要在多处各自 `seq++`（会有竞态），集中在一个地方 |
| 8 | **急停语义分清** | `ESTOP_LATCH` 是**锁存**，恢复必须 `CLEAR_ESTOP`；不要用"发速度 0"当急停 |
| 9 | **不要靠 `t_ms` 做时间** | 只有 ms 分辨率且是固件侧时钟；用 `time.monotonic()` |
| 10 | **ROS2 回调不阻塞** | 串口 IO 一律丢到独立线程/timer，绝不在订阅回调里 `read()` |

---

## 7. 常见坑（按踩坑概率排序）

| # | 坑 | 现象 | 正确做法 |
|---|---|---|---|
| 1 | **不周期发下行** | 车刚动一下就停，`state=LINK_LOST` | 20ms 周期发，`ttl_10ms=0` |
| 2 | **`seq` 不递增 / 重放** | 固件拒收，只刷新链路 | 每帧 `seq = (seq+1) & 0xFFFF` |
| 3 | **拿"我发了 ENABLE"当"车在动"** | 上层以为在跑，其实 `state=DISABLED`/`OBSTACLE` | 判据用 `state == RUN` / `UpFrame.motion_allowed` |
| 4 | **没共地 / 波特率不对** | 全是解析错误，`rx_err_cnt` 疯涨 | 共地；115200 8N1；示波器量位宽 8.68µs |
| 5 | **把 `us_age` 当"传感器健康度"** | 开阔地一直报警 | 它是**数据年龄**；无回波时 `us_*=0xFFFF` 是正常的 |
| 6 | **"无回波 = 传感器坏"** | 误判故障 | 固件按"轮次不推进"判失效（`US_STALE`） |
| 7 | **在订阅回调里 `read()`** | `cmd_vel` 延迟、executor 卡死 | 收线程独立 |
| 8 | **`ttl_10ms` 填太大** | 旧命令继续生效 | 保持 0（默认 200ms）或 ≤20 |
| 9 | **用"目标 0"当停车** | 低速时残留抖动 / 反向驱动 | 用 `ENABLE` 清零（软停车）或 `ESTOP_LATCH` |
| 10 | **忽视 `reset_reason=3(IWDG)`** | 反复莫名复位 | 捕获并打日志，查固件卡死 |
| 11 | **一次发超大目标** | 被固件裁剪，行为与预期不符 | 上位机自己限幅到 ±`CHASSIS_MAX_WHEEL_MMPS`（当前 300） |
| 12 | **半帧/坏帧导致永久失步** | 解不出帧 | 用 `FrameStreamParser`（已处理重同步），别手写 `find(b'\xAA\x55')` 切片 |

---

## 8. 依赖的外部事实（写驱动前必须先确认）

| # | 项 | 现状 | 影响 |
|---|---|---|---|
| 1 | **`WHEEL_DIAMETER_MM`** | car_v3 填 **100.46mm**（驱动齿盘分度圆直径，R=50.23） | 影响 `speed_*` 的 mm/s、限速真值、里程计 |
| 2 | **轮距 `L_mm`** | car_v3 填 **324mm**（履带中心距） | 差速换算；里程计还需滑移系数 |
| 3 | 编码器标定 | `WHEEL_COUNTS_PER_REV = 3120`（新电机实测：输出轴 1 圈 ≈ 3128 counts） | 不匹配会让轮速 rps / mm/s 全线偏移 |
| 4 | 物理层 | 当前是板内 TTL，长线不可靠 | 长走线/靠近动力线 → 考虑 RS-485 或加隔离 |
| 5 | 硬件安全链 | 急停输入 / 驱动器 EN / TIM1 Break / 低压 **均未接线** | 安全完全依赖软件 + 通信；详见 `TOOLS/ACCEPTANCE.md` §4 |

---

## 9. 调试与验证流程（按顺序走）

```bash
# ── 第 0 步：不需要硬件，先证明协议实现是对的 ──
python TOOLS/test_rdk_x5_protocol.py -v      # 34 项，应全 OK
python TOOLS/rdk_x5_comm.py --selftest       # CRC + 上下行黄金向量

# ── 第 1 步：打通链路（车架空 / 脱开电机！）──
python TOOLS/rdk_x5_comm.py /dev/ttyUSB0 --verbose --speed 0
#   期望: 100Hz 上行、缺帧=0、state 从 BOOT -> DISABLED

# ── 第 2 步：低风险动一下（架空）──
python TOOLS/rdk_x5_comm.py /dev/ttyUSB0 --speed 100 --duration 5

# ── 第 3 步：跑故障注入（11 项）──
python TOOLS/fault_inject.py --port /dev/ttyUSB0
#   覆盖: 失联、急停锁存、软停车、命令有效期、坏 CRC、半帧、噪声、
#         突发帧、序号重放、超速限幅、上行 seq 连续
```

把 ROS2 节点接上后，用同样顺序复测：

1. `ros2 topic echo /chassis/state` —— 看 `BOOT → DISABLED → RUN`
2. `ros2 topic pub /cmd_vel ...` —— **架空**验证方向符号（`linear.x>0` 两轮同向正转）
3. 拔掉 X5 的 TX（或 `kill -STOP` 节点）—— **≤500ms** 内 `state → LINK_LOST`
4. `ros2 service call /chassis/estop std_srvs/srv/SetBool "{data: true}"` —— `state → ESTOP`，且
   持续发 `cmd_vel` **不能**把它拉回 `RUN`
5. 再 `{data: false}` 解除 —— 应回到 `DISABLED`（不是立刻 `RUN`，要重新 `cmd_vel` 才动）

---

## 10. 一分钟排查表

| 现象 | 最可能的原因 | 先查 |
|---|---|---|
| `state` 一直 `BOOT` | 下行到不了固件 | TX/RX 是否接反、共地、波特率、`rx_err_cnt` |
| 一直 `LINK_LOST` | 下发不周期 / 发送线程卡死 | `seq` 是否递增、周期是否 <500ms、串口是否被别的进程占用 |
| `state=DISABLED` 不动 | `flags bit0` 没置 | `build_down(..., flags=CMD_ENABLE)` |
| `rx_err_cnt` 持续增长 | **你发的帧**格式/CRC 错 | 是否用了旧版协议（v1 累加和）？直接用 `build_down()` |
| `tx_drop_cnt` 增长 | 上行拥塞 | 别把上行周期改密；检查 Tx 环（256B）是否被卡 |
| 一挂 `cmd_vel` 就慢 | 收线程占了回调线程 | 串口 IO 移到独立线程 |
| 里程计越走越偏 | 转向滑移未修正（`K_SLIP`） | 原地转半圈标定 `K_SLIP`；轮径已按 car_v3 填 100.46mm |
| 急停解不掉 | 只发了 `ENABLE` | 必须显式 `CMD_CLEAR_ESTOP` |

---

## 附：相关文件索引

| 文件 | 用途 |
|---|---|
| `TOOLS/PROTOCOL.md` | 协议规范（给人看的权威说明） |
| `TOOLS/x5_protocol.py` | **驱动直接复用的**编解码库（零依赖） |
| `TOOLS/rdk_x5_comm.py` | CLI + `Stm32Link` 参考实现 |
| `TOOLS/test_rdk_x5_protocol.py` | 34 项离线一致性测试 |
| `TOOLS/fault_inject.py` | 11 项 HIL 故障注入 |
| `TOOLS/ACCEPTANCE.md` | 实机安全验收清单 |
| `SYSTEM/comm/comm_protocol.h` | 固件侧协议定义（唯一真值） |
| `SYSTEM/comm/comm.h` | 固件侧传输层与统计口径 |
| `SYSTEM/safety/chassis.h` | 状态机 / flags / 限幅参数的**可调项** |

---

## 附录 A：首次联通测试（把 TOOLS/*.py 拷到 X5 之后怎么验）

### A.1 接线

```
   X5（40pin UART 或 USB-TTL）              GD32F407（USART2）
   ┌──────────────────┐                     ┌──────────────────┐
   │  TX  ────────────┼────────────────────►│  PA3   RX        │
   │  RX  ◄───────────┼─────────────────────│  PA2   TX        │
   │  GND ────────────┼─────────────────────│  GND             │
   └──────────────────┘                     └──────────────────┘
             ↑ 必须交叉接：一端 TX → 另一端 RX
```

| 注意项 | 说明 |
|---|---|
| **RX/TX 必须交叉** | 最常见错误。X5 的 TX 接底盘主控的 **RX(PA3)** |
| **必须共地** | 只接两根信号线不共地 → 收到乱码或什么都收不到 |
| **电平 3.3V** | X5 排针**不耐 5V**。用 3.3V 的 USB-TTL，不要用 5V 电平的适配器（底盘主控侧 PA2/PA3 是 5V 容忍，但 X5 不是） |
| **不要占用系统串口** | 若设备节点上挂着登录控制台（`cat /proc/cmdline` 里的 `console=`），换一个 UART |
| **40pin UART 需先使能** | RDK X5 的排针 UART 一般要先在系统的外设配置工具里打开（按 D-Robotics 官方文档），否则节点不存在或不可用 |

### A.2 在 X5 上找设备节点、给权限

```bash
# 依赖（pyserial）
python3 -c "import serial; print('pyserial', serial.__version__)"
# 若无: sudo apt install python3-serial

# 找设备
ls -l /dev/serial/by-id/           # USB-TTL 推荐走这里，名字稳定
dmesg | grep -i tty | tail -20     # 常见 /dev/ttyUSB0；40pin 常见 /dev/ttyS1 之类
ls -l /dev/ttyS*

# 权限（否则 Permission denied）
sudo usermod -aG dialout $USER     # 之后需重新登录（或 reboot）
# 临时: sudo chmod 666 /dev/ttyUSB0
```

### A.3 三级验证（从「端口本身」到「真的联通」）

**L1 —— 只验 X5 串口本身好不好（硬件回环，先不接 STM32）**

拔掉与 STM32 的连接，用一根杜邦线**短接 X5 的 TX 与 RX**，然后：

```bash
python3 - <<'PY'
import serial, time
from x5_protocol import build_down, parse_down, FrameStreamParser

PORT = "/dev/ttyUSB0"        # ← 改成实际设备
ser = serial.Serial(PORT, 115200, timeout=0.3)
ser.reset_input_buffer()

sent = build_down(seq=1, target_left=0, target_right=0, flags=0, ttl_10ms=0)
ser.write(sent); time.sleep(0.1)
got = ser.read(64)
ser.close()

print("发出:", sent.hex().upper())
print("收回:", got.hex().upper())
print("一致:", got == sent)
print("可解析帧数:", len(FrameStreamParser("down").feed(got)))
PY
```

- 输出 `一致: True` / `可解析帧数: 1` → **X5 串口与 pyserial 没问题**，接下来一定是接线或固件的问题。
- 收回为空 → 回环线没接好、设备名不对、或权限不足。

**L2 —— 离线自检（不需要任何硬件）**

```bash
cd <你放 TOOLS 的目录>
python3 rdk_x5_comm.py --selftest        # CRC + 上下行黄金向量
python3 test_rdk_x5_protocol.py -v       # 34 项，应全 OK
```

**L3 —— 接上 STM32，实测联通**

先把**车架空 / 脱开电机**，STM32 已烧录固件并上电，然后：

```bash
python3 rdk_x5_comm.py /dev/ttyUSB0 --verbose --speed 0
```

期望看到（每秒约 100 行）：

```
已打开 /dev/ttyUSB0 @115200，下行周期 20ms，Ctrl-C 退出
[#    1 t=    0.01s BOOT         fl=-       ] vL=     0 vR=     0mm/s us=... 
** 底盘状态 -> RUN flags=['LINK_OK','MOTION_EN']
[#    2 t=    0.02s RUN          fl=LINK_OK,MOTION_EN] vL=     0 vR=     0mm/s ...
```
按 `Ctrl-C` 退出，会打印统计与状态轨迹（`BOOT -> RUN`）。

想一次性看到**帧率 / 缺帧 / 固件侧错误计数**，用下面这段（不需要额外文件）：

```bash
python3 - <<'PY'
import time
import serial
from x5_protocol import (FrameStreamParser, parse_up, build_down,
                         CMD_ENABLE, LINK_TIMEOUT_MS)

PORT = "/dev/ttyUSB0"        # ← 改成实际设备
DUR  = 5.0                   # 观察时长

ser = serial.Serial(PORT, 115200, timeout=0.02)
p = FrameStreamParser("up")
t0 = time.monotonic(); next_tx = t0
seq = 0; n = 0; bad = 0; gaps = 0; last_seq = None; last = None

while time.monotonic() - t0 < DUR:
    for raw in p.feed(ser.read(4096)):
        f = parse_up(raw)
        if f is None:
            bad += 1; continue
        if last_seq is not None and f.seq != ((last_seq + 1) & 0xFFFF):
            gaps += 1
        last_seq, last = f.seq, f
        n += 1
        if n <= 3 or n % 200 == 0:
            print(f"#{f.seq:5d} {f.state_name:12s} vL={f.speed_left:6d} vR={f.speed_right:6d} "
                  f"rx_err={f.rx_err_cnt:5d} tx_drop={f.tx_drop_cnt:5d} us_age={f.us_age_ms}")
    # 20ms 周期下发（目标 0，不动车），保证不失联
    if time.monotonic() - next_tx >= 0.02:
        next_tx = time.monotonic()
        seq = (seq + 1) & 0xFFFF
        ser.write(build_down(seq=seq, target_left=0, target_right=0, flags=CMD_ENABLE))

dt = time.monotonic() - t0
print("\n=== 结果 ===")
print(f"上行帧数 {n}    实测帧率 {n/dt:.1f} Hz   (期望 ~100)")
print(f"解析失败 {bad}  解析器错误 crc={p.stat_crc_err} len={p.stat_len_err} "
      f"type={p.stat_type_err} tail={p.stat_tail_err}")
print(f"上行缺帧 {gaps}")
if last:
    print(f"固件侧 rx_err_cnt={last.rx_err_cnt}  tx_drop_cnt={last.tx_drop_cnt}  "
          f"state={last.state_name}  fault={last.fault_code}")
print("结论:", "联通 OK" if (n > 0 and gaps == 0 and bad == 0) else "有问题，见下表")
ser.close()
PY
```

### A.4 判定「联通」的标准

| 判据 | 期望值 | 不满足说明 |
|---|---|---|
| 上行帧数 | 5s 内 ≈ **500**（帧率 ~100 Hz） | 太少 → 波特率不对 / 丢字节 / 主循环被拖 |
| 上行解析失败 `bad` | **0** | >0 → 线太长/干扰/波特率不准 |
| 解析器错误 `crc/len/type/tail` | **全 0** | 有值 → 电气层质量差（缩短线、远离电机线、共地） |
| 上行缺帧 `gaps` | **0** | >0 → 丢帧，查带宽与主循环 |
| `state` | 从 `BOOT` → **`RUN`** | 一直 `BOOT` → 下行没到固件（TX/RX 接反？） |
| `rx_err_cnt` | **不增长** | 增长 → **你发的帧固件解不出**（多半是两端协议版本不一致） |
| `tx_drop_cnt` | 不增长 | 增长 → 上行拥塞 |
| `fault_code` | 0 (`NONE`) | 非 0 → 读 §3.4，`8=IWDG_RESET` 说明固件被看门狗复位过 |

### A.5 排错顺序（按这个顺序查，别跳）

| 现象 | 先查 |
|---|---|
| L1 回环也不通 | 设备名、权限（`dialout`）、回环线是否真短接、串口是否被别的进程占用（`sudo lsof /dev/ttyUSB0`） |
| 收不到任何字节 | **TX/RX 接反**、没共地、STM32 没上电/没烧录、X5 排针 UART 没使能 |
| 收到字节但全是 CRC/长度错 | 波特率不是 115200、共地不良、线太长、用了 5V 电平适配器 |
| 一直 `BOOT` | 下行没到 STM32（同样先查 TX/RX 与共地）；用 X5 排针时确认该 UART 不是系统 console |
| `state=LINK_LOST` 反复出现 | 你发得太慢/发送线程被卡（周期必须 <500ms，建议 20ms） |
| `rx_err_cnt` 增长 | 两端协议版本不一致（是不是拿旧版 v1 的累加和帧在发？）→ 统一用 `build_down()` |
| 帧率明显低于 100 Hz | `ser.read()` 太小导致缓冲积压；或 STM32 主循环被拖（查固件 `LOOP_STALL`） |

### A.6 固件侧交叉确认（有第二根 USB-TTL 的话）

把 USART1（PA9/PA10，115200）接 USB-TTL，用串口助手看：

- 上电横幅必须包含 `comm selftest: PASS (fail mask:0x00)` —— 证明**固件侧**协议实现也对。
- 发控制台命令 `S` —— 打印状态快照（状态、目标、编码器、IMU、超声、GPS、**通信统计、串口错误**）。
- 发 `T` —— 重跑协议自检。
- 发 `E` —— **软件急停锁存**（不依赖上位机，是最可靠的"立刻停车"通道）。

> 判定联通只看 X5 侧输出就够了；固件侧只用于区分「是通信问题」还是「是固件问题」。
