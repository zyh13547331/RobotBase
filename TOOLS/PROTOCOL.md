# GD32 ↔ RDK X5 通信协议 v2

> 唯一权威定义在代码里：
> - 帧格式/CRC/解析状态机：`SYSTEM/comm/comm_protocol.h`（平台无关）
> - 传输层（DMA 收 + 中断发）：`SYSTEM/comm/comm.h/.c`
> - 上位机实现：`TOOLS/x5_protocol.py`
>
> 本文档是给人看的说明。**任何字段改动都要同步改这三处**，
> 否则 `TOOLS/test_rdk_x5_protocol.py` 会立刻失败（它会交叉比对 C 头文件常量
> 与固件里的黄金向量表）。

物理层：USART2，PA2=TX → X5 RX，PA3=RX ← X5 TX，115200 8N1，必须共地。

---

## 1. 相对旧版（v1）改了什么，为什么

| 项 | v1 | v2 | 原因 |
|---|---|---|---|
| 校验 | 逐字节累加和 1 字节 | CRC-16/CCITT-FALSE | 累加和可被“抵消性错误”骗过；CRC-16 能可靠检出单/双比特错误和短突发错误 |
| 上行长度 | 45 字节 | 60 字节 | 增加 state/flags/故障码/复位原因/数据年龄/错误计数/电池电压与电量 |
| 下行长度 | 15 字节 | 19 字节 | 增加命令序号 seq 与有效期 ttl |
| 下行重放 | 无防护 | seq 必须单调递增 | 串口噪声或上位机重发旧帧不能重复执行命令 |
| 命令有效性 | 只看 500ms 链路超时 | seq + ttl + 链路超时 | 命令有明确有效期，过期即视为无命令 |
| 限速 | 无 | 固件内裁剪 + 斜坡 + 反向保护 | 任意合法校验的极大速度值不再能直接进 PID |
| 状态 | 只有“链路活/死” | 7 个底盘状态 + 8 个 flags 位 | 上位机能区分“未使能/失联/急停/障碍/传感器故障” |
| 发送入队 | 逐字节，可能半帧上线 | 先查整帧空间，再原子提交 | 缓冲中途满不再产生“半帧 + 帧数照加” |
| 接收 | RXNE 逐字节中断 | DMA circular + IDLE | 中断执行时间与内容无关，高波特率下不丢字节 |

---

## 2. 帧格式

```
AA 55 | len | type | payload... | crc16(LE) | BB
```

- `len` = 整帧字节数（含帧头/CRC/帧尾）
- `crc16` = CRC-16/CCITT-FALSE（poly 0x1021，init 0xFFFF，不反转，无末异或），
  计算范围 = `frame[2 : len-3]`（即 len/type + payload）
- 多字节一律**小端**
- 校验失败、长度不符、类型不符、帧尾不符 → **整帧丢弃**并计数，不做任何部分采纳

### 2.1 上行 0x01（STM32 → X5，100 Hz，60 字节）

| off | size | 字段 | 说明 |
|----:|----:|------|------|
| 0 | 2 | `AA 55` | 帧头 |
| 2 | 1 | `len` | = 60 |
| 3 | 1 | `type` | = 0x01 |
| 4 | 2 | `seq` | u16，每帧 +1，回绕 |
| 6 | 4 | `t_ms` | u32，系统运行毫秒（**32 位**，不会再 65.5s 回绕） |
| 10 | 1 | `state` | 见 §3 状态枚举 |
| 11 | 1 | `flags` | 见 §3 flags |
| 12 | 4 | `speed_left` | i32，左轮实际轮速 mm/s |
| 16 | 4 | `speed_right` | i32，右轮实际轮速 mm/s |
| 20 | 2 | `yaw` | i16，0.01° |
| 22 | 2 | `pitch` | i16，0.01° |
| 24 | 2 | `roll` | i16，0.01° |
| 26 | 2 | `us_left` | u16，cm，`0xFFFF` = 无效/超量程/无回波 |
| 28 | 2 | `us_center` | u16，cm |
| 30 | 2 | `us_right` | u16，cm |
| 32 | 1 | `us_age` | u8，超声数据年龄 ×10ms，`0xFF` = 从未更新 |
| 33 | 1 | `gps_fix` | u8，0=无效 1=单点 2=差分 |
| 34 | 1 | `gps_sat` | u8，卫星数 |
| 35 | 4 | `longitude` | f32，度 |
| 39 | 4 | `latitude` | f32，度 |
| 43 | 4 | `altitude` | f32，米 |
| 47 | 1 | `fault_code` | u8，最近故障码（见 §3） |
| 48 | 1 | `reset_reason` | u8，上次复位原因 |
| 49 | 1 | `imu_age` | u8，IMU 数据年龄 ×10ms，`0xFF` = 从未更新 |
| 50 | 2 | `rx_err_cnt` | u16，下行解析错误累计（低 16 位） |
| 52 | 2 | `tx_drop_cnt` | u16，上行整帧被丢弃数（低 16 位） |
| 54 | 2 | `batt_mv` | u16，电池电压 mV，0 = 采样未就绪/失败 |
| 56 | 1 | `batt_pct` | u8，电量 0~100，`0xFF` = 未知 |
| 57 | 2 | `crc16` | 范围 `[2:57]` |
| 59 | 1 | `tail` | = 0xBB |

> `us_age` / `imu_age` 是**数据年龄**，不是“传感器有没有坏”。
> 决策方（X5）必须按有效期拒绝陈旧数据；底盘自身也按
> `CHASSIS_US_STALE_MS` / `CHASSIS_IMU_STALE_MS` 处理（见 §4）。

### 2.2 下行 0x02（X5 → STM32，19 字节）

| off | size | 字段 | 说明 |
|----:|----:|------|------|
| 0 | 2 | `AA 55` | 帧头 |
| 2 | 1 | `len` | = 19 |
| 3 | 1 | `type` | = 0x02 |
| 4 | 2 | `seq` | u16，**必须单调递增**（回绕按有符号 16 位判断） |
| 6 | 1 | `flags` | 见 §3 下行 flags |
| 7 | 1 | `ttl_10ms` | u8，命令有效期 ×10ms；`0` = 用固件默认 20（200ms），并夹在 [5,100] |
| 8 | 4 | `target_left` | i32，左轮目标轮速 mm/s |
| 12 | 4 | `target_right` | i32，右轮目标轮速 mm/s |
| 16 | 2 | `crc16` | 范围 `[2:16]` |
| 18 | 1 | `tail` | = 0xBB |

**上位机必须周期性发送**（建议 20ms）。原因见下节。

---

## 3. 状态与位定义

### 3.1 底盘状态 `state`

| 值 | 名称 | 含义 | 是否会动 |
|---:|------|------|---------|
| 0 | `BOOT` | 上电后尚未收到任何合法下行帧 | 否 |
| 1 | `DISABLED` | 已收到命令但未使能 / 命令已超期 | 否 |
| 2 | `RUN` | 正常受控运行 | **是** |
| 3 | `LINK_LOST` | 下行超时（>500ms 无合法帧） | 否 |
| 4 | `ESTOP` | 急停已锁存 | 否 |
| 5 | `OBSTACLE` | 近障碍强制停车（自动恢复） | 否 |
| 6 | `SENSOR_FAULT` | 必需传感器采样停滞 | 否 |
| 7 | `FAULT` | 内部故障已锁存（异常/看门狗复位） | 否 |

判定优先级：`FAULT > ESTOP > OBSTACLE > SENSOR_FAULT > LINK_LOST > DISABLED > RUN`。

**只有 `state == RUN` 才会输出 PWM；其他任何状态都执行 `Wheel_SafeStop()`**
（关 PWM + 清方向脚 + 清 PID 积分与历史），而不是“把目标写成 0”。

### 3.2 上行 `flags`

| 位 | 名称 | 含义 |
|---|---|---|
| 0x01 | `LINK_OK` | 下行链路在超时窗口内 |
| 0x02 | `MOTION_EN` | 允许运动（等价于 `state == RUN`） |
| 0x04 | `ESTOP` | 急停已锁存 |
| 0x08 | `OBSTACLE` | 近障碍停车中 |
| 0x10 | `IMU_STALE` | IMU 数据过期 |
| 0x20 | `US_STALE` | 超声采样停滞（≠ 无回波） |
| 0x40 | `FAULT` | 内部故障已锁存 |
| 0x80 | `CMD_EXPIRED` | 当前无有效在期命令 |

### 3.3 下行 `flags`

| 位 | 名称 | 含义 |
|---|---|---|
| 0x01 | `ENABLE` | 使能运动；清零则进入 `DISABLED`（软停车，可自动恢复） |
| 0x02 | `CLEAR_ESTOP` | 解除急停锁存（确认现场安全后再发） |
| 0x04 | `CLEAR_FAULT` | 清除锁存故障（需序号递增，防重放） |
| 0x08 | `ESTOP_LATCH` | 请求急停**锁存**，必须用 `CLEAR_ESTOP` 解除 |

### 3.4 故障码 `fault_code`

`0=NONE 1=NMI 2=HARDFAULT 3=MEMMANAGE 4=BUSFAULT 5=USAGEFAULT 6=STACK
7=ASSERT 8=IWDG_RESET 9=LOOP_STALL 10=SENSOR_LOST`

其中 1~8 属于**阻塞类**：上电时若发现上次记录了这类故障，
底盘会直接锁存 `FAULT` 并禁止运动，必须显式 `CLEAR_FAULT`。

### 3.5 复位原因 `reset_reason`

`0=UNKNOWN 1=POR 2=SOFTWARE 3=IWDG 4=WWDG 5=LOWPOWER`

记录在 RTC 后备寄存器里，掉电/普通复位都不丢。

---

## 4. 安全语义（上位机必须遵守）

1. **周期性下发**：固件 500ms 收不到合法下行帧即判失联 → `LINK_LOST` → 直接安全停车。
   上位机发送周期建议 ≤20ms，且要能容忍单帧丢失。
2. **不要用“目标 0”代替“停车”**：真正停车用 `flags bit0 = 0` 或 `ESTOP_LATCH`。
   固件侧的急停路径是绕过 PID 的（关 PWM + 清方向 + 清 PID），不是把 setpoint 写 0。
3. **限速**：单帧目标原始值超过 ±2000mm/s 先被夹住，再限幅到
   `CHASSIS_MAX_WHEEL_MMPS`（默认 300mm/s）。另有加速度斜坡
   （默认 500mm/s² 加速 / 1000mm/s² 减速）。
   左右目标符号相反（原地转向）时会再等比缩放到 `CHASSIS_PIVOT_SCALE`（默认 50%）。
4. **反向保护**：目标方向与车轮实际转向相反、且车轮仍在明显转动时，
   固件把目标钳到 0，等车轮慢下来才反向——避免“反向制动/反向驱动”。
5. **近障碍**：任一路超声有效距离 < `CHASSIS_US_STOP_CM`（默认 10cm）持续 2 拍
   → `OBSTACLE` 停车；< `CHASSIS_US_SLOW_CM`（默认 30cm）线性限速。
6. **无回波 ≠ 传感器坏**：开阔场地下 HC-SR04 本来就不回波，固件按“范围内无障碍”处理，
   传感器真正的失效由“测量轮次完全不推进”判定（`us_stale`）。
7. **序号检查**：固件丢弃非递增 seq 的命令（只刷新链路存活）。上位机也应检查上行 seq
   是否连续——丢帧不等于通信正常。

---

## 5. 时序与带宽

| 项 | 值 |
|---|---|
| 上行速率 | 100 Hz（每个 10ms 控制拍一帧），60 字节/帧 ≈ 6.0 kB/s |
| 下行速率 | 建议 20~50 Hz，19 字节/帧 |
| 115200 8N1 容量 | 11.52 kB/s |
| 占用率 | 约 50~58%（含下行），有余量但不宜再显著加长上行帧 |
| 命令有效期默认 | 200ms（`ttl_10ms = 0` 时的固件默认值） |
| 链路超时 | 500ms |
| 帧间超时 | 100ms（半帧超过此时长即丢弃） |

---

## 6. 上位机最小实现

```python
from x5_protocol import build_down, parse_up, FrameStreamParser, CMD_ENABLE

parser = FrameStreamParser("up")
seq = 0

# 收：字节流 -> 帧
for raw in parser.feed(ser.read(256)):
    f = parse_up(raw)
    if f:
        print(f.state_name, f.speed_left, f.speed_right, f.flag_names)

# 发：每 20ms 一次，seq 递增
seq = (seq + 1) & 0xFFFF
ser.write(build_down(seq=seq, target_left=200, target_right=200, flags=CMD_ENABLE))
```

完整可用实现见 `TOOLS/rdk_x5_comm.py`（含 seq 连续性检查与状态轨迹记录）。

---

## 7. 验证现状

| 验证 | 手段 | 状态 |
|---|---|---|
| 帧格式/CRC/解析器一致性 | `python TOOLS/test_rdk_x5_protocol.py`（34 项，含 C 头文件常量比对、固件黄金向量比对） | 已跑通 |
| 固件侧编码与解析 | 上电自动执行 `Comm_SelfTest()`，USART1 打印 `comm selftest: PASS`；也可用控制台命令 `T` 重跑 | 需上机确认 |
| 错误帧拒绝/重同步/丢字节 | 同上（含单比特翻转、半帧、噪声、丢字节 4 类注入） | 需上机确认 |
| 通信与安全联锁 | `python TOOLS/fault_inject.py --port COMx`（11 个用例） | 需上机确认 |
| 实机安全验收 | 见 `TOOLS/ACCEPTANCE.md` | 待做 |

---

## 8. 固件 OTA 协议（Bootloader / A-B 双分区）

固件远程升级复用同一 USART2 和同一 `AA 55 | len | type | payload | crc16 | BB`
帧包络，新增 `type=0x10`（OTA_CTRL，X5→GD32）与 `type=0x12`（OTA_UP，
GD32→X5）。`0x01/0x02` 底盘遥测/命令协议保持不变。

完整的 Flash 布局、A/B 槽位、Metadata、升级/回滚流程与 `TOOLS/gd32_ota.py`
用法见 [`TOOLS/OTA.md`](OTA.md)。
