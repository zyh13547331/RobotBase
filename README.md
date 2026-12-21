# RobotBase — GD32F407 底盘控制器

巡检车底盘控制固件：GD32F407VET6（LQFP100，512KB Flash）+ ST 标准外设库（StdPeriph）+ Keil MDK（AC5），
裸机架构（`SYSTEM_SUPPORT_OS=0`），通过 USART2 与 RDK X5 通信。

```
RDK X5  ──USART2(115200, 二进制帧)──  GD32F407VET6  ──PWM/方向──  电机驱动器
   │                                      │
   │                                      ├─ TIM2/TIM3 编码器（左右轮）
   │                                      ├─ TIM4 + HC-SR04 ×3（超声波）
   │                                      ├─ UART5  BNO085（姿态）
   │                                      ├─ USART6 GPS（NMEA）
   │                                      └─ USART1 调试/控制台
```

---

## 1. 快速开始

```bash
# 1) 编译（Keil 命令行，可做 CI 构建门禁）
#    引入 OTA Bootloader 后有三个工程（地址不同，必须分别构建）：
#      Bootloader: USER/Bootloader.uvprojx -> OBJ_BOOT/Bootloader.hex (0x08000000)
#      App A:      USER/Template.uvprojx   -> OBJ_A/Template.hex      (0x08020000)
#      App B:      USER/App_B.uvprojx      -> OBJ_B/Template_B.hex    (0x08040000)
"D:\Keil5\UV4\UV4.exe" -r USER/Bootloader.uvprojx -j0 -o build_boot.log
"D:\Keil5\UV4\UV4.exe" -r USER/Template.uvprojx   -j0 -o build_a.log
"D:\Keil5\UV4\UV4.exe" -r USER/App_B.uvprojx      -j0 -o build_b.log
#    每个都期望：0 Error(s), 0 Warning(s)

# 2) 主机侧协议测试（不需要硬件，34 项）+ OTA 离线测试
python TOOLS/test_rdk_x5_protocol.py -v
python TOOLS/test_gd32_ota.py

# 3) 上位机侧工具自检（不需要硬件）
python TOOLS/rdk_x5_comm.py --selftest

# 4) 连板子：看遥测并下发速度
python TOOLS/rdk_x5_comm.py COM7 --speed 200 --verbose
python TOOLS/rdk_x5_comm.py /dev/ttyS3 --speed 200      # RDK X5 上

# 5) 通信/安全故障注入（11 个用例，含失联、急停锁存、坏 CRC、半帧…）
python TOOLS/fault_inject.py --port COM7

# 6) 固件 OTA（详见 TOOLS/OTA.md；X5 上先停 ROS 整机栈释放 /dev/ttyS1）
python TOOLS/gd32_ota.py --port /dev/ttyS1 --query
```

烧录后 USART1 会打印启动横幅，正常应包含：

```
===== RobotBase boot =====
reset:POR boot:1 fault:NONE cnt:0
ctrl tick:10ms(100.0Hz) TIM6 PSC:8399 ARR:99
stack used:... / 1024 bytes (at risk:0)
comm selftest: PASS (fail mask:0x00)
System Init Done.
```

调试口控制台命令（一行一个字符 + 回车）：

| 键 | 作用 |
|---|---|
| `E` | **急停锁存**（立即进安全停车，需显式解除） |
| `R` | 解除急停/故障锁存 |
| `S` | 打印状态快照（状态、目标、编码器、IMU、超声、GPS、通信统计、串口错误、`us_blind`） |
| `C` | 打印性能（TIM6 实测周期、各 ISR 最坏耗时、ISR 超预算次数、栈水位、主循环停滞计数） |
| `T` | 重跑协议自检 |

> `E` 是**没有上位机时也能立刻停车**的软件通道。

---

## 2. 硬件资源与接线（GD32F407VET6，LQFP100）

| 外设 | 用途 | 引脚 | 备注 |
|---|---|---|---|
| TIM1 CH1/CH2 | 左/右轮 PWM | PA8 / PE11 | 同一时基，167.8kHz（需按驱动器手册确认） |
| TIM3 | 左编码器 | PB4/PB5 | 编码器模式 TI12，捕获极性反转；**PB4 与 NJTRST 复用，需分别在接/不接调试器下验证** |
| TIM2 | 右编码器 | PA0/PA1 | 编码器模式 TI12，捕获极性反转 |
| TIM4 CH1/2/3 | HC-SR04 Echo 捕获 | PD12/13/14 | 1MHz 计数 |
| GPIO | HC-SR04 Trig | PD9/10/11 | 输出 |
| TIM6 | 系统控制拍 | — | **10ms / 100Hz**（`SYS_TIM_PSC=8400-1`，`ARR=100-1`） |
| USART1 | 调试/控制台 | PA9/PA10 | 非阻塞发送（环形缓冲 + TXE 中断） |
| USART2 | RDK X5 | PA2/PA3 | DMA circular + IDLE 收，TXE 中断发 |
| UART5 | BNO085 | PD2(RX)/PC12(TX) | RVC 欧拉角 19 字节帧 |
| USART6 | GPS | PC6(TX)/PC7(RX) | NMEA0183，9600；LQFP100 **无 PORT G**，原 PG9/PG14 不可用 |
| 方向脚 | 左/右电机 | PB12/13（左）、PB14/15（右） | |
| ADC1_IN4 | 电池电压采样 | PA4 | 外部分压后输入；分压比宏 `BATT_VDIV_RATIO`（2026-11-26 实测标定 9.58，换分压网络需重新定标） |
| GPIO | GPS 电源使能 GPSON_OFF | PA15 | 复位后为 JTDI，`Timer_FreeJtagPins()` 关 JTAG 后才可用；默认上电使能 |
| IWDG | 看门狗 | — | 标称 1s（IRC32K 40kHz/64，reload 625） |

### 2.1 接线清单（引脚 -> 对接对象）

| GD32 引脚 | 信号 | 接到 |
|---|---|---|
| PA8 | TIM1_CH1（左轮 PWM） | 左侧驱动器 PWM 输入 |
| PE11 | TIM1_CH2（右轮 PWM） | 右侧驱动器 PWM 输入 |
| PB12 / PB13 | 左轮 DIR1 / DIR2 | 左侧驱动器方向输入 |
| PB14 / PB15 | 右轮 DIR1 / DIR2 | 右侧驱动器方向输入 |
| PB4 / PB5 | TIM3_CH1/CH2（左编码器 A/B） | 左电机编码器 A/B |
| PA0 / PA1 | TIM2_CH1/CH2（右编码器 A/B） | 右电机编码器 A/B |
| PD9 / PD10 / PD11 | 超声 Trig（左/中/右） | HC-SR04 Trig |
| PD12 / PD13 / PD14 | 超声 Echo（TIM4_CH1/2/3） | HC-SR04 Echo |
| PD2 | UART5_RX | BNO085 的 TX |
| PC12 | UART5_TX | BNO085 的 RX |
| PC7 | USART6_RX | GPS 模块 TX |
| PC6 | USART6_TX | GPS 模块 RX |
| PA4 | ADC1_IN4（电池电压） | 电池分压网络输出（实测分压比 9.58:1，PA4 上限 3.3V 对应约 31.6V） |
| PA15 | GPSON_OFF（GPS 电源开关） | GPS 模块电源使能脚（高电平有效，`GPS_PWR_ACTIVE_HIGH` 可改） |
| PA2 | USART2_TX | RDK X5 的 RX |
| PA3 | USART2_RX | RDK X5 的 TX |
| PA9 / PA10 | USART1 TX/RX | USB-TTL 调试串口 |

必须共地：GD32、两个驱动器、编码器电源、各模块 GND 连到一起。
驱动器供电 12V（与电机额定一致）；编码器供电按模块规格（5V/3.3V）单独引。

### 2.2 本次改造（换板到 GD32 + 换电机 + 履带）需要动的线

| 项 | 动作 |
|---|---|
| 主控芯片 | STM32F407ZGT6（LQFP144）→ **GD32F407VET6（LQFP100）**，引脚数减少，**PORT F / PORT G 不可用** |
| GPS | **PG9/PG14 → PC6(TX)/PC7(RX)**（原引脚在 LQFP100 上不存在），两根信号线必须挪 |
| 编码器 A/B | 物理右轮接 TIM2(PA0/PA1)、左轮接 TIM3(PB4/PB5)（与宏名相反）；已用**固件对调**处理，**插头不用动**，但接好后仍须按 §2.3 复核 |
| 其他模块 | BNO085(PD2/PC12)、超声(PD9~PD14)、X5(PA2/PA3)、调试(PA9/PA10)、方向脚(PB12~PB15)、PWM(PA8/PE11) 在 LQFP100 上引脚不变，接线照旧 |
| 右轮 PWM | 仍是 PE11（TIM1_CH2）。早期版本用 PD12，该脚现为 TIM4 超声 Echo 捕获 |
| 左右电机与驱动器 | 两套都换；PWM/方向四线与上表对齐 |
| 编码器电源与地 | 确认与主控共地，否则计数乱跳 |
| Keil 工程 | 必须装 `GigaDevice.GD32F4xx_DFP`，Device 选 **GD32F407VE**（IROM 自动变 512KB + 换 GD32 Flash 算法），否则下载校验失败 |

### 2.3 接线后必做的方向确认

接好线不要直接跑闭环，先用开环模式验一轮：

1. `timer_config.h` 改 `OPEN_LOOP_TEST 1` 并烧录（台架、架空轮子）
2. 观察 `S` 命令输出中的 `ENC L: / R:`，或开环模式下的 `L: / R:` 打印
3. 给正 PWM + 正方向，两侧应同时满足：轮子朝**前**转，且计数**递增**
4. 不满足时按此修：

| 现象 | 修改项 |
|---|---|
| 轮朝前转但计数递减 | `ENC_LEFT_INVERT` / `ENC_RIGHT_INVERT` 取反 |
| 轮朝后转但计数递增 | 对调该侧 `LEFT_DIR1_*` / `LEFT_DIR2_*`（或 `RIGHT_DIR1_*` / `RIGHT_DIR2_*`）引脚宏 |
| 轮朝后转且计数递减 | 上面两条都改 |

5. 验完把 `OPEN_LOOP_TEST` 改回 **0**（生产必须为 0）

时钟：HSE 8MHz → PLL_M=8/N=336/P=2 → SYSCLK 168MHz；APB1=42MHz（定时器 84MHz）、APB2=84MHz（定时器 168MHz）。
换 GD32 后**仍沿用 ST 的 `system_stm32f4xx.c` 与 `startup_stm32f40_41xxx.s`**（PLL 寄存器兼容，
StdPeriph 库也照用）；已把 `HSE_STARTUP_TIMEOUT` 加大到 `0x0FFFF` 以适应 GD32 较慢的晶振起振，
Flash 等待周期同为 5WS。

---

## 3. 目录结构

```
CORE/                 CMSIS + 启动文件（含导出的栈边界符号 __initial_stack/__StackBottom）
FWLIB/                ST 标准外设库
USER/                 main.c、Function.c/h、stm32f4xx_it.c、Keil 工程
SYSTEM/
  time/               timer_config：时基/PWM/编码器 + 控制周期唯一真值
  wheel/              motor_drive（寄存器级）+ motor_control（闭环/换向静默/安全停车）+ pid
  safety/chassis      ★ 底盘安全监督器（状态机 + 限幅 + 斜坡 + 避障 + 反向保护）
  comm/               comm_protocol（平台无关帧编解码/CRC/自检）+ comm（DMA/中断传输层）
  fault/fault_log     ★ 故障码 / 复位原因（RTC 后备寄存器）/ IWDG
  perf/perf_mon       ★ DWT 周期计数（ISR 耗时）、栈水位
  ultrasonic/ gps/ bno085/ usart/ delay/ sys/
TOOLS/                上位机协议库、示例、测试、故障注入、文档
OBJ/                  Keil 构建产物（不要进版本管理）
```

★ = 本次重构新增。

---

## 4. 安全模型（重要）

**核心原则：目标速度置零 ≠ 安全停车。**
真正停车是 `Wheel_SafeStop()`：关 PWM + 方向脚归零 + 清 PID 积分与历史，
并且禁止在没有静默期的情况下立刻又朝反方向驱动。

```
每 10ms（TIM6 中断）
  1. Timer_TickHook()        DWT 实测控制周期
  2. time_ms++
  3. Chassis_Update()        安全评估（与被控对象同拍，不经主循环）
        ├─ 读下行命令快照 / 链路超时
        ├─ 读传感器年龄（超声轮次、IMU 时间戳）
        ├─ 状态决策 FAULT>ESTOP>OBSTACLE>SENSOR_FAULT>LINK_LOST>DISABLED>RUN
        ├─ 限幅 + 斜坡 + 反向保护
        └─ 输出 setpoint（counts/s）
  4. Motor_Control_Update()  仅 RUN 时执行 Wheel_Update(PID)；
                             其他状态一律 Wheel_SafeStop()
```

- **失联**：>500ms 无合法下行帧 → `LINK_LOST` → 停车（判定在中断里，主循环卡死也会触发）
- **急停**：`ESTOP_LATCH`（下行位）或控制台 `E` → 锁存，普通使能帧无法绕过
- **近障碍**：<10cm 停车（去抖+迟滞），10~30cm 线性限速
- **传感器过期**：超声采样轮次停滞 >1.5s → `SENSOR_FAULT`
- **超声全体无回波**：轮次正常推进但三路都拿不到有效距离 >3s（Echo 线脱落/探头失效）→ `SENSOR_FAULT`
  （与"采样停滞"互补：前者是驱动/定时器死了，后者是能采样但看不见。开关 `CHASSIS_US_BLIND_REQUIRE`）
- **故障锁存**：HardFault/看门狗复位等 → 上电即 `FAULT`，禁止自动恢复运动，需显式清除
- **异常处理**：先关功率级 → 记录现场（PC/LR/CFSR 进 RTC 后备寄存器）→ 复位
- **看门狗**：只在主循环正常完成一轮时喂狗；主循环卡死或 TIM6 节拍停止都会触发复位

**目前安全联锁完全是软件层。**
硬件级通道（独立急停输入、驱动器 EN、TIM1 Break、低电压、驱动器 fault 回读）
尚未接线，代码里已留好接入位置，详见 `TOOLS/ACCEPTANCE.md` 第 4 节。

---

## 5. 通信协议

见 `TOOLS/PROTOCOL.md`（v2：CRC-16、命令序号、命令有效期、限速/斜坡、状态回报）。

上位机最小实现（Python）：

```python
from x5_protocol import build_down, parse_up, FrameStreamParser, CMD_ENABLE
```

---

## 6. 已知约束 / 待办

| 项 | 说明 |
|---|---|
| `WHEEL_DIAMETER_MM` | car_v3 按驱动齿盘分度圆填 **100.46**（R=50.23，`timer_config.h`）；上车后按地面距离法复测 |
| `PIN_LEFT/RIGHT` 换向语义 | 方向脚"两低"是刹车还是滑行取决于驱动器，需查手册确认 |
| TIM1 PWM 频率 | 167.8kHz，需按驱动器手册与温升确认；改动后要重新标定 PID 输出量程 |
| 左编码器 PB4 | 与 NJTRST 复用，需在接/不接调试器两种情况下验证计数 |
| 重新接线后 | 必须重跑 §2.3 的方向确认，否则闭环可能变正反馈（反馈与指令反向） |
| IWDG 超时 | IRC32K 40kHz 约 ±40% 偏差，实际 0.6~1.7s |
| 主控芯片 | GD32F407VET6（LQFP100 / 512KB Flash）；原 STM32F407ZGT6 已弃用 |
| `OBJ/` 构建产物 | 不要提交；`OBJ/Template.build_log.htm` 含工具许可信息，勿外发 |
| `OPEN_LOOP_TEST` | **生产必须为 0**（=1 会旁路整个安全监督器） |
| 历史文档 | 原厂 ALIENTEK 示例说明已移除（与当前工程无关）；`readme.txt` 为 ASCII 版入口说明 |

完整的待确认项与验收步骤见 `TOOLS/ACCEPTANCE.md`。
