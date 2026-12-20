#ifndef __TIMER_CONFIG_H
#define __TIMER_CONFIG_H

#include "stm32f4xx.h"

// ========== 用户需填写的参数 ==========

// ===== 控制模式开关 =====
// 1: 开环测试模式（固定 PWM 转动/手动标定）
// 0: PID 闭环模式（TIM6 中断执行 PID 闭环控制）
#define OPEN_LOOP_TEST      0

// 开环测试参数
#define OPEN_LOOP_PWM       300    // 开环测试 PWM 占空比 (0~PWM_TIM_ARR)
#define OPEN_LOOP_LEFT_DIR  1       // 左轮：-1 反转，1 正转
#define OPEN_LOOP_RIGHT_DIR 1       // 右轮：-1 反转，1 正转

// ===== 控制周期（全工程唯一真值）=====
// 时钟推导（F407, HSE=8MHz, PLL_M=8, PLL_N=336, PLL_P=2）：
//   SYSCLK = HCLK = 168MHz,  APB1 = HCLK/4 = 42MHz,  APB2 = HCLK/2 = 84MHz
//   APBx 分频 != 1 时定时器时钟 = APBxClk x2：
//     TIM1(PWM) / TIM4(超声) 时钟 = 168MHz
//     TIM2/TIM3(编码器) / TIM6(系统) 时钟 = 84MHz
//  注：TIM6 时钟为 84MHz，不是 168MHz（早期 PSC=16800 实际得到 20ms）
#define CTRL_TICK_MS        10u                     // 控制/上报周期 (ms) = 100Hz
#define CTRL_DT_S           (0.001f * (float)CTRL_TICK_MS)
#define CTRL_TICK_HZ        (1000u / CTRL_TICK_MS)

// 定时常量（供 init 与自检共用）
#define TIM6_INPUT_HZ       (84000000u)             // TIM6 计数时钟 = 84MHz
#define SYS_TIM_TICK_HZ     (10000u)                // 分频后计数频率 = 10kHz

// 系统节拍：TIM6 ISR 每 CTRL_TICK_MS 递增一次；单调递增、永不回零。
// 32 位读写是原子的，可直接在中断/主循环同时访问。
// ⚠ 全工程唯一声明处（定义在 SYSTEM/bsp/bsp_system.c），驱动层通过本头文件获取。
extern volatile uint32_t time_ms;

// ===== PWM 定时器（左右轮共用 TIM1，同频同源）=====
// 左轮 PWM: TIM1_CH1 -> PA8
// 右轮 PWM: TIM1_CH2 -> PE11
// PWM 频率 = 168MHz / (PSC+1) / (ARR+1) = 167.8kHz
// TODO(硬件待确认)：该频率是否在驱动器允许范围内，需查驱动器手册并测温升；
//   若需降低，改 ARR（如 4199 -> 40kHz）后必须重新标定 PID 输出量程。
#define PWM_TIM             TIM1                    // 左右轮 PWM 定时器
#define PWM_TIM_CLK_EN()    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE)
#define PWM_TIM_ARR         1000                    // 自动重装载值，决定 PWM 频率
#define PWM_TIM_PSC         0                       // 预分频器

// 左轮 PWM 通道/引脚 (TIM1_CH1 -> PA8)
#define PWM_LEFT_CHANNEL    TIM_Channel_1
#define PWM_LEFT_PORT       GPIOA                   // 左轮 PWM 引脚端口
#define PWM_LEFT_CH1_PIN    GPIO_Pin_8              // 左轮 PWM 引脚 (TIM1_CH1)
#define PWM_LEFT_CH1_SRC    GPIO_PinSource8         // 左轮 PWM 引脚源

// 右轮 PWM 通道/引脚 (TIM1_CH2 -> PE11)
#define PWM_RIGHT_CHANNEL   TIM_Channel_2
#define PWM_RIGHT_TIM       PWM_TIM                 // 与左轮同一个定时器
#define PWM_RIGHT_CH2_PORT  GPIOE                   // 右轮 PWM 引脚端口
#define PWM_RIGHT_CH2_PIN   GPIO_Pin_11             // 右轮 PWM 引脚 (TIM1_CH2 = PE11)
#define PWM_RIGHT_CH2_SRC   GPIO_PinSource11        // 右轮 PWM 引脚源

// 2. 左轮编码器定时器（物理左轮编码器实际接在 TIM3 / PB4-PB5）
#define ENC_LEFT_TIM        TIM3
#define ENC_LEFT_CLK_EN()   RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE)
#define ENC_LEFT_PORT       GPIOB
#define ENC_LEFT_PIN_CH1    GPIO_Pin_4   // TIM3_CH1 (PB4)
#define ENC_LEFT_PIN_CH2    GPIO_Pin_5   // TIM3_CH2 (PB5)
#define ENC_LEFT_AF         GPIO_AF_TIM3

// 3. 右轮编码器定时器（物理右轮编码器实际接在 TIM2 / PA0-PA1）
#define ENC_RIGHT_TIM       TIM2
#define ENC_RIGHT_CLK_EN()  RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE)
#define ENC_RIGHT_PORT      GPIOA
#define ENC_RIGHT_PIN_CH1   GPIO_Pin_0   // TIM2_CH1 (PA0)
#define ENC_RIGHT_PIN_CH2   GPIO_Pin_1   // TIM2_CH2 (PA1)
#define ENC_RIGHT_AF        GPIO_AF_TIM2

// ===== 编码器计数方向（左右独立取值，需实测确定）=====
// 符号约定：正 PWM + 正方向 = 车体前进 = 编码器计数递增。
// 任一侧违反该约定将形成正反馈：误差符号恒定，PID 输出饱和至满量程。
// 实现方式：TI12 模式下将 CH1 捕获极性取反（Rising -> Falling）即反转计数方向。
//   两侧必须只反相其中一路；两路同时反相等效于未反相。
// 判定方法（开环，固定 PWM 与方向）：
//   轮朝前转 且 计数递增  -> 取 0
//   轮朝前转 但 计数递减  -> 取 1（A/B 相序反）
//   轮朝后转 且 计数递增  -> 电机 dir1/dir2 接反，需对调该侧 DIR 引脚宏
// 注：INVERT 描述的是"该 TIM 通道 + 所接编码器"所需的极性，
//     因此左右轮接线互换后这两个值保持不变（跟随物理轮）。
// 标定记录：
//   2026-10-19  GD32 平台开环实测（dir=+1、PWM=300）：两轮均朝车头转，
//               但 TIM3/TIM2 计数递减，两路输入极性均需反相。
//   2026-11-19  对调 DIR 引脚（PB12<->13、PB14<->15）后复测：
//               前进时两轮反馈均为负值，故两路各再翻转一次。
//   2026-12-20  car_v3：电机装向与旧车相反，MOTOR_*_DIR_INVERT 已置 1；
//               同时编码器极性与旧车相反，ENC_*_INVERT 左右各取反一次。
//   当前取值满足"正 PWM + 正方向 = 前进 = 计数递增"。
#define ENC_LEFT_INVERT     0
#define ENC_RIGHT_INVERT    1

// 4. 系统定时器（CTRL_TICK_MS 中断）
#define SYS_TIM             TIM6
#define SYS_TIM_CLK_EN()    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM6, ENABLE)
#define SYS_TIM_IRQn        TIM6_DAC_IRQn
#define SYS_TIM_IRQHandler  TIM6_DAC_IRQHandler
// 84MHz / 8400 = 10kHz (0.1ms)；计数 100 次 = 10ms = 100Hz
#define SYS_TIM_PSC         ((TIM6_INPUT_HZ / SYS_TIM_TICK_HZ) - 1u)        // = 8400 - 1
#define SYS_TIM_ARR         ((SYS_TIM_TICK_HZ / CTRL_TICK_HZ) - 1u)         // = 100 - 1
// 编译期校验：若分频不整除会悄悄改变控制周期，这里直接报错
typedef char timer_cfg_psc_ok[(TIM6_INPUT_HZ % SYS_TIM_TICK_HZ) == 0u ? 1 : -1];
typedef char timer_cfg_arr_ok[(SYS_TIM_TICK_HZ % CTRL_TICK_HZ) == 0u ? 1 : -1];
typedef char timer_cfg_psc_range_ok[((TIM6_INPUT_HZ / SYS_TIM_TICK_HZ) <= 65536u) ? 1 : -1];

// 5. 可选额外系统定时器 (如 TIM7 或 TIM5)
// #define EXTRA_TIM           TIM7
// #define EXTRA_TIM_CLK_EN()  RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM7, ENABLE)
// #define EXTRA_TIM_IRQn      TIM7_IRQn

// ========== 函数声明 ==========

void Timer_PWM_Init(void);
void Timer_Encoder_Init(TIM_TypeDef* TIMx, GPIO_TypeDef* GPIOx, uint16_t pin_ch1, uint16_t pin_ch2, uint8_t AF);
// 释放 PB3/PB4/PA15（JTAG 默认占用），须在 Timer_Encoder_Init(ENC_RIGHT_*) 之前调用，
// 否则 TIM3_CH1(PB4) 收不到右编码器 A 相。只关 JTAG-DP，保留 SWD。
void Timer_FreeJtagPins(void);
// 两段式：Init() 只配时基（不开中断/NVIC）；Start() 在电机句柄、PID、
// 安全状态就绪后才清 UIF 并使能中断与计数。
void Timer_System_Init(void);
void Timer_System_Start(void);
void Timer_TickHook(void);          // 由 TIM6 ISR 每拍调用（实测周期用）
// 用 DWT 周期计数实测 TIM6 中断间隔
uint32_t Timer_GetMeasuredTickMs(void);
uint32_t Timer_GetMeasuredTickNs(void);
uint32_t Timer_GetMeasuredTickCount(void);
// void Timer_Extra_Init(void); // 如需额外定时器

// ===== 电机方向引脚 =====
// 标定记录（2026-10 实测，接线：左 PB12/PB13、右 PB14/PB15，电机镜像安装）：
//   按原始接法，dir=+1 时两轮转向不能满足"均朝车头"的要求，
//   因此左右两侧 DIR 各对调一次，使 dir=+1 对应车体前进
//   （与"正 PWM + 正方向 = 前进 + 编码器递增"的约定一致）。
// 注意：对调 DIR 会改变该侧电机实际转向，编码器计数方向随之变化，
//       修改后必须按 README §2.3 重新标定两侧 ENC_*_INVERT。
#define LEFT_DIR1_PORT      GPIOB
#define LEFT_DIR1_PIN       GPIO_Pin_13    // 原 GPIO_Pin_12
#define LEFT_DIR2_PORT      GPIOB
#define LEFT_DIR2_PIN       GPIO_Pin_12    // 原 GPIO_Pin_13

#define RIGHT_DIR1_PORT     GPIOB
#define RIGHT_DIR1_PIN      GPIO_Pin_15    // 原 GPIO_Pin_14
#define RIGHT_DIR2_PORT     GPIOB
#define RIGHT_DIR2_PIN      GPIO_Pin_14    // 原 GPIO_Pin_15

// ===== 电机输出方向软件反相（按实车安装方向标定）=====
// 0 = 不反相（旧车）；1 = 反相（car_v3 电机装向相对旧车相反、按前进却倒转时设 1）。
// 注意：电机功率方向翻转后，编码器极性必须同步翻转（ENC_*_INVERT），
//   否则闭环会把反馈当负值，PID 输出饱和、速度拉满。
//   验证：正前进指令下 /diagnostics 的 speed_left/right 必须为正。
#define MOTOR_LEFT_DIR_INVERT   1
#define MOTOR_RIGHT_DIR_INVERT  1

// ===== 左右电机通道交叉（按实车接线标定）=====
// 0 = 逻辑左轮→motor_left/PWM_CH1/TIM3，右轮→motor_right/PWM_CH2/TIM2
// 1 = 左右接线互换：逻辑左轮→motor_right/PWM_CH2/TIM2，右轮→motor_left/PWM_CH1/TIM3
// car_v3 当前是“前进正确、左/右转向反” → 置 1。
#define MOTOR_SWAP_LEFT_RIGHT   1

// ===== 轮速标定 =====
// 电机（2026-10 更换）：母线 12V，空载输出 183rpm，电机轴 11000rpm，减速比 1:60。
// 实测：输出轴每转约 3128 counts（控制台 S 命令读取 ENC 差值）。
//   3120 = 13 线/电机轴转 x 60 x TI12 四倍频。
//   校验：183rpm = 3.05rps，对应空载上限 3.05 x 3120 = 9516 counts/s。
//   分辨率：2rps 时每 10ms 约 62 counts，±1 count 约相当于 ±0.016rps。
#define WHEEL_COUNTS_PER_REV  3120
// 履带几何（car_v3）：驱动齿盘分度圆半径 R=50.23mm，即直径 100.46mm；
//   左右履带中心距 324mm（齿盘/履带中心 Y=±162mm），
//   履带外廓长 391.2mm / 宽 60mm / 高 132.2mm。
//   注意：46.23mm 是齿盘外径/齿顶半径，里程换算必须用分度圆 R=50.23。
// 2026-11-19 旧车地面距离法实测标定记录：D_eff=54mm（旧主动轮）；
//   换 car_v3 后按建模描述改用分度圆直径 100.46mm：
//   counts/mm = 3120/(pi*100.46) = 9.886
#define WHEEL_DIAMETER_MM     100.46f   // car_v3 驱动齿盘分度圆直径（mm）

// ===== 轮速单位换算（全工程共用）=====
//   rps      = counts/s / WHEEL_COUNTS_PER_REV
//   counts/s = mm/s * WHEEL_COUNTS_PER_REV / (pi * 轮径)
#define WHEEL_CIRC_MM         (3.14159265f * (float)WHEEL_DIAMETER_MM)
#define WHEEL_COUNTS_TO_MMPS(c)  ((float)(c) * WHEEL_CIRC_MM / (float)WHEEL_COUNTS_PER_REV)
#define WHEEL_MMPS_TO_COUNTS(v)  ((float)(v) * (float)WHEEL_COUNTS_PER_REV / WHEEL_CIRC_MM)

// ===== PID 参数（速度控制）=====
// 反馈与目标统一用 counts/s：rps = counts/s / WHEEL_COUNTS_PER_REV
// PID 输出为 PWM(-PWM_TIM_ARR~+PWM_TIM_ARR)，>0 正转，<0 反转。
// 增益按分辨率 3120 counts/圈 换算，基准：满 PWM 对应误差约 2.3rps。
//   满 PWM 误差 = PWM_TIM_ARR/Kp = 1000/0.14 = 7143 counts/s ≈ 2.3rps
// 以下为初值，需台架实测整定。
// PID_*_SPEED_RPS 仅为参考值，不参与运行：实际 setpoint 由下行帧经
// Chassis 限幅/斜坡后给出（Chassis_GetSetpointLeft/Right）。
#define PID_LEFT_SPEED_RPS    1.5f                        // 目标轮速（转/秒）→ 4680 counts/s ≈ 473 mm/s
#define PID_LEFT_KP           0.14f
#define PID_LEFT_KI           0.23f
#define PID_LEFT_KD           0.0f
#define PID_LEFT_SETPOINT     (PID_LEFT_SPEED_RPS * WHEEL_COUNTS_PER_REV)   // = SPEED_RPS×3120

#define PID_RIGHT_SPEED_RPS   1.5f                        // 目标轮速（转/秒）→ 4680 counts/s ≈ 473 mm/s
#define PID_RIGHT_KP          0.14f
#define PID_RIGHT_KI          0.23f
#define PID_RIGHT_KD          0.0f
#define PID_RIGHT_SETPOINT    (PID_RIGHT_SPEED_RPS * WHEEL_COUNTS_PER_REV)  // = SPEED_RPS×3120

// PID 微分/积分时间尺度统一取控制周期，避免时基与 dt 不一致
#define PID_DT                CTRL_DT_S

#endif
