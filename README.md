# RobotBase — STM32F407 底盘控制器

巡检车底盘控制固件：STM32F407ZGT6 + 标准外设库（StdPeriph）+ Keil MDK（AC5），
裸机架构（`SYSTEM_SUPPORT_OS=0`），通过 USART2 与 RDK X5 通信。

```
RDK X5  ──USART2(115200, 二进制帧)──  STM32F407  ──PWM/方向──  电机驱动器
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
"D:\Keil5\UV4\UV4.exe" -r USER/Template.uvprojx -j0 -o build.log
#    期望：0 Error(s), 0 Warning(s)

# 2) 主机侧协议测试（不需要硬件，34 项）
python TOOLS/test_rdk_x5_protocol.py -v

# 3) 上位机侧工具自检（不需要硬件）
python TOOLS/rdk_x5_comm.py --selftest

# 4) 连板子：看遥测并下发速度
python TOOLS/rdk_x5_comm.py COM7 --speed 200 --verbose
python TOOLS/rdk_x5_comm.py /dev/ttyS3 --speed 200      # RDK X5 上

# 5) 通信/安全故障注入（11 个用例，含失联、急停锁存、坏 CRC、半帧…）
python TOOLS/fault_inject.py --port COM7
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

## 2. 硬件资源

| 外设 | 用途 | 引脚 | 备注 |
|---|---|---|---|
| TIM1 CH1/CH2 | 左/右轮 PWM | PA8 / PE11 | 同一时基，167.8kHz（需按驱动器手册确认） |
| TIM2 | 左编码器 | PA0/PA1 | 编码器模式 TI12，捕获极性反转 |
| TIM3 | 右编码器 | PB4/PB5 | **PB4 与 NJTRST 复用，需分别在接/不接调试器下验证** |
| TIM4 CH1/2/3 | HC-SR04 Echo 捕获 | PD12/13/14 | 1MHz 计数 |
| GPIO | HC-SR04 Trig | PD9/10/11 | 输出 |
| TIM6 | 系统控制拍 | — | **10ms / 100Hz**（`SYS_TIM_PSC=8400-1`，`ARR=100-1`） |
| USART1 | 调试/控制台 | PA9/PA10 | 非阻塞发送（环形缓冲 + TXE 中断） |
| USART2 | RDK X5 | PA2/PA3 | DMA circular + IDLE 收，TXE 中断发 |
| UART5 | BNO085 | PD2(RX)/PC12(TX) | RVC 欧拉角 19 字节帧 |
| USART6 | GPS | PG9(RX)/PG14(TX) | NMEA0183，9600 |
| 方向脚 | 左/右电机 | PB12/13（左）、PB14/15（右） | |
| IWDG | 看门狗 | — | 标称 1s（LSI 32kHz/64，reload 500） |

时钟：HSE 8MHz → PLL_M=8/N=336/P=2 → SYSCLK 168MHz；APB1=42MHz（定时器 84MHz）、APB2=84MHz（定时器 168MHz）。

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
- **近障碍**：<25cm 停车（去抖+迟滞），25~60cm 线性限速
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
| `WHEEL_DIAMETER_MM` | 当前占位 **65**，影响 mm/s 换算与限速真值，**必须实测修正** |
| `PIN_LEFT/RIGHT` 换向语义 | 方向脚"两低"是刹车还是滑行取决于驱动器，需查手册确认 |
| TIM1 PWM 频率 | 167.8kHz，需按驱动器手册与温升确认；改动后要重新标定 PID 输出量程 |
| 右编码器 PB4 | 与 NJTRST 复用，需在接/不接调试器两种情况下验证计数 |
| IWDG 超时 | LSI 32kHz 有 ±40% 偏差（17~47kHz），实际 0.68~1.9s |
| `OBJ/` 构建产物 | 不要提交；`OBJ/Template.build_log.htm` 含工具许可信息，勿外发 |
| `OPEN_LOOP_TEST` | **生产必须为 0**（=1 会旁路整个安全监督器） |
| 历史文档 | `readme_alientek_legacy.txt`、`README/README.txt` 为原厂示例，与当前工程无关 |

完整的待确认项与验收步骤见 `TOOLS/ACCEPTANCE.md`。
