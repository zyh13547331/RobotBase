#include "function.h"
#include "usart.h"
#include "ota_meta.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>
#include <stdio.h>

// 全局对象（motor_left/right、pid_left/right、wheel_left/right、time_ms）
// 统一定义在 SYSTEM/bsp/bsp_system.c，此处通过 bsp_system.h 的 extern 访问。

static BNO085_Data_t imu;

// ===== RDK X5 通信 =====
static Comm_UpPayload_t comm_up;    // 上行帧装配缓存

// 控制环就绪门控：TIM6 中断可能在初始化完成前触发，此标志用于阻止输出
static volatile uint8_t s_control_ready = 0;

// R8/FW-2：关键任务心跳（Watchdog_LoopPass 检查；任一停摆则停喂狗）
static volatile uint32_t s_hb_comm   = 0u;
static volatile uint32_t s_hb_sensor = 0u;
static volatile uint32_t s_hb_health = 0u;

// ============================================================
//  上电阶段将功率级置于安全态
//  从复位到 GPIO 配置完成之间的窗口内，PWM 与方向脚处于浮空输入状态，
//  驱动器可能误判输入，因此先全部拉低，随后由 Timer/Motor 初始化接管。
// ============================================================
static void Motor_Pins_SafeState(void)
{
    GPIO_InitTypeDef g;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOB | RCC_AHB1Periph_GPIOE, ENABLE);

    g.GPIO_Mode  = GPIO_Mode_OUT;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    g.GPIO_OType = GPIO_OType_PP;
    g.GPIO_PuPd  = GPIO_PuPd_DOWN;

    // 方向脚：两路都拉低（停止/刹车，具体语义需对照驱动器手册）
    g.GPIO_Pin = LEFT_DIR1_PIN;
    GPIO_Init(LEFT_DIR1_PORT, &g);
    GPIO_ResetBits(LEFT_DIR1_PORT, LEFT_DIR1_PIN);

    g.GPIO_Pin = LEFT_DIR2_PIN;
    GPIO_Init(LEFT_DIR2_PORT, &g);
    GPIO_ResetBits(LEFT_DIR2_PORT, LEFT_DIR2_PIN);

    g.GPIO_Pin = RIGHT_DIR1_PIN;
    GPIO_Init(RIGHT_DIR1_PORT, &g);
    GPIO_ResetBits(RIGHT_DIR1_PORT, RIGHT_DIR1_PIN);

    g.GPIO_Pin = RIGHT_DIR2_PIN;
    GPIO_Init(RIGHT_DIR2_PORT, &g);
    GPIO_ResetBits(RIGHT_DIR2_PORT, RIGHT_DIR2_PIN);

    // PWM 脚：TIM1 接管前先作为普通输出拉低
    g.GPIO_Pin = PWM_LEFT_CH1_PIN;
    GPIO_Init(PWM_LEFT_PORT, &g);
    GPIO_ResetBits(PWM_LEFT_PORT, PWM_LEFT_CH1_PIN);

    g.GPIO_Pin = PWM_RIGHT_CH2_PIN;
    GPIO_Init(PWM_RIGHT_CH2_PORT, &g);
    GPIO_ResetBits(PWM_RIGHT_CH2_PORT, PWM_RIGHT_CH2_PIN);
}

void Init(void)
{
    // 0) NVIC 优先级分组：必须在任何 NVIC_Init 之前调用，且仅调用一次。
    //    StdPeriph 的 NVIC_Init 依据 SCB->AIRCR.PRIGROUP 反推优先级位宽；
    //    当 PRIGROUP 为复位值 0 时，该计算会下溢，导致所有中断 IP 被写为 0
    //    （即优先级机制完全失效）。
    //    分组 2 = 2 位抢占 + 2 位子优先级，与本工程各处 pre 0~3 / sub 0~3 一致。
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    // 1) 最早期：将功率级置为安全态（覆盖引脚未配置前的浮空窗口）
    Motor_Pins_SafeState();

    delay_init(168);
    uart_init(115200);

    // 1) 故障/复位原因必须最早读取：其余代码均可能清除 RCC 标志
    FaultLog_Init();

    // 2) 性能监控（DWT）：ISR 计时与栈水位均依赖此项
    Perf_Init();
    Perf_SetIsrBudgetUs(PERF_ID_TIM6,    500u);   // 控制环预算 500us（周期 10ms）
    Perf_SetIsrBudgetUs(PERF_ID_TIM4,    100u);
    Perf_SetIsrBudgetUs(PERF_ID_USART2,  100u);
    Perf_SetIsrBudgetUs(PERF_ID_UART5,   100u);
    Perf_SetIsrBudgetUs(PERF_ID_USART6,  100u);

    // 3) 定时器：PWM / 编码器 / 系统时基
    //    Timer_System_Init() 仅配置时基，不开启中断，也不启动计数，
    //    实际启动在步骤 10 中完成。
    //    首先释放 PB4：复位后该引脚被 JTAG(NJTRST) 占用，若不释放，
    //    TIM3_CH1 将无法接收到右编码器 A 相信号。仅关闭 JTAG-DP，保留 SWD。
    Timer_FreeJtagPins();
    Timer_PWM_Init();
    Timer_Encoder_Init(ENC_LEFT_TIM, ENC_LEFT_PORT, ENC_LEFT_PIN_CH1, ENC_LEFT_PIN_CH2, ENC_LEFT_AF);
    Timer_Encoder_Init(ENC_RIGHT_TIM, ENC_RIGHT_PORT, ENC_RIGHT_PIN_CH1, ENC_RIGHT_PIN_CH2, ENC_RIGHT_AF);
    Timer_System_Init();

    // 3.5) 电源监控：电池采样(PA4/ADC1_IN4) + GPS 电源使能(PA15)
    //      必须在 Timer_FreeJtagPins() 之后调用：PA15 复位后为 JTDI，
    //      若未先关闭 JTAG-DP，GPIO 配置将不生效。
    Power_Init();

    // 4) 传感器与通信
    Ultrasonic_Init(); // HC-SR04（TIM4 输入捕获测距）
    BNO085_Init();     // 姿态传感器（UART5）
    GPS_Init(9600);    // GPS（USART6）
    Comm_Init();       // RDK X5（USART2, DMA 接收 + 中断发送）

    // 5) 填充电机句柄（参数来自 timer_config.h 的宏）
    // 【2026-12-27】实测：命令 L 转的是物理右轮、命令 R 转的是物理左轮
    // （12-23 左右电机/编码器硬件对调留下的）。这里把两侧硬件资源互换，
    // 让逻辑 left 对应物理左轮，否则 cmd_vel 的转向会是反的。
    motor_left.pwm_tim = PWM_TIM;
    motor_left.pwm_channel = PWM_RIGHT_CHANNEL; // (原 left) 物理左轮
    motor_left.pwm_period = PWM_TIM_ARR;
    motor_left.dir1_port = RIGHT_DIR1_PORT;
    motor_left.dir1_pin = RIGHT_DIR1_PIN;
    motor_left.dir2_port = RIGHT_DIR2_PORT;
    motor_left.dir2_pin = RIGHT_DIR2_PIN;
    motor_left.encoder_tim = ENC_RIGHT_TIM;
    Motor_Init(&motor_left);

    motor_right.pwm_tim = PWM_RIGHT_TIM; // 右轮 PWM 与左轮同用 TIM1（已整合）
    motor_right.pwm_channel = PWM_LEFT_CHANNEL; // (原 right) 物理右轮
    motor_right.pwm_period = PWM_TIM_ARR;
    motor_right.dir1_port = LEFT_DIR1_PORT;
    motor_right.dir1_pin = LEFT_DIR1_PIN;
    motor_right.dir2_port = LEFT_DIR2_PORT;
    motor_right.dir2_pin = LEFT_DIR2_PIN;
    motor_right.encoder_tim = ENC_LEFT_TIM;
    Motor_Init(&motor_right);

    // 6) PID 参数（dt 与控制周期严格一致）
    PID_Init(&pid_left);
    pid_left.Kp = PID_LEFT_KP;
    pid_left.Ki = PID_LEFT_KI;
    pid_left.Kd = PID_LEFT_KD;
    pid_left.setpoint = 0.0f;              // 目标由安全监督器给定
    pid_left.output_max = MOTOR_PWM_MAX;   // 与 PWM 硬上限一致，让 PID 自己的抗饱和生效
    pid_left.output_min = -PWM_TIM_ARR;
    pid_left.dt = PID_DT;

    PID_Init(&pid_right);
    pid_right.Kp = PID_RIGHT_KP;
    pid_right.Ki = PID_RIGHT_KI;
    pid_right.Kd = PID_RIGHT_KD;
    pid_right.setpoint = 0.0f;
    pid_right.output_max = MOTOR_PWM_MAX;   // 与 PWM 硬上限一致，让 PID 自己的抗饱和生效
    pid_right.output_min = -PWM_TIM_ARR;
    pid_right.dt = PID_DT;

    // 7) 轮控制器（含换向静默与安全停车）
    Wheel_Init(&wheel_left,  &motor_left,  &pid_left);
    Wheel_Init(&wheel_right, &motor_right, &pid_right);

    // 8) 安全监督器：会读取上电时的故障锁存（如看门狗复位）
    memset(&comm_up, 0, sizeof(comm_up));
    Chassis_Init(&wheel_left, &wheel_right);

    // 9) 看门狗：放在最后启动，避免初始化耗时导致误复位
    Watchdog_Init();
    // R8/FW-2：登记关键任务心跳
    Watchdog_RegisterHeartbeat(&s_hb_comm);
    Watchdog_RegisterHeartbeat(&s_hb_sensor);
    Watchdog_RegisterHeartbeat(&s_hb_health);

    // 启动诊断
    printf("\r\n===== RobotBase boot =====\r\n");
    printf("reset:%s boot:%lu fault:%s cnt:%lu\r\n",
           FaultLog_ResetReasonToString(FaultLog_GetResetReason()),
           (unsigned long)FaultLog_GetBootCount(),
           FaultLog_CodeToString(FaultLog_GetLastFault()),
           (unsigned long)FaultLog_GetFaultCount());
    printf("ctrl tick:%ums(%.1fHz) TIM6 PSC:%u ARR:%u\r\n",
           (unsigned)CTRL_TICK_MS, (double)CTRL_TICK_HZ,
           (unsigned)SYS_TIM_PSC, (unsigned)SYS_TIM_ARR);
    printf("stack used:%lu/%lu bytes (at risk:%d)\r\n",
           (unsigned long)Perf_StackUsedBytes(), (unsigned long)Perf_StackSizeBytes(),
           (int)Perf_StackIsAtRisk());
    // 延时时间基准：0=DWT 1=TIM4 2=软件循环（DWT 不自增时会回落到 TIM4）
    printf("delay tb:%u (0=DWT 1=TIM4 2=LOOP) dwt_ok:%d\r\n",
           (unsigned)delay_timebase(),
           (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0u ? 1 : 0);

    // 协议层自检：CRC 标准向量 + 上行/下行黄金向量 + 故障注入
    // （与 TOOLS/test_rdk_x5_protocol.py 使用同一组期望值）
    {
        uint8_t f = Comm_SelfTest();
        printf("comm selftest: %s (fail mask:0x%02X)\r\n",
               (f == 0u) ? "PASS" : "FAIL", (unsigned)f);
    }
    if (Chassis_IsFaultLatched()) {
        printf("[WARN] fault latched (%s): motion blocked until cleared\r\n",
               FaultLog_CodeToString((FaultCode_t)Chassis_GetFaultCode()));
        printf("[WARN] send downlink CLEAR_FAULT or press 'R' on console\r\n");
    }
    /* R7/FW-1：传感器联锁启动时显式打印（宏全关时显式告警）*/
    printf("INTERLOCK: US_LIMIT=%d US_REQUIRE=%d US_BLIND_REQ=%d IMU_REQUIRE=%d%s\r\n",
           CHASSIS_US_LIMIT_ENABLE, CHASSIS_US_REQUIRE,
           CHASSIS_US_BLIND_REQUIRE, CHASSIS_IMU_REQUIRE,
           (CHASSIS_US_LIMIT_ENABLE == 0 && CHASSIS_US_REQUIRE == 0 &&
            CHASSIS_US_BLIND_REQUIRE == 0 && CHASSIS_IMU_REQUIRE == 0)
               ? "  [WARN] SENSOR INTERLOCKS ALL DISABLED (bench config)" : "");
    printf("System Init Done.\r\n");

    // 10) 万事俱备：清 UIF -> 开中断/NVIC -> 启动计数
    s_control_ready = 1;
    Timer_System_Start();
}

/**
 * @brief  100Hz 控制拍（TIM6 中断）
 *         只有底盘处于 RUN 状态才会走 PID；其余任何状态都绕过 PID
 *         直接执行经验证的安全停车，绝不用“把目标写成 0”来代替停车。
 */
/* TODO 2026-12-27 临时诊断：读回当前 PWM 占空比（CCR），借上行帧
   的 rx_err_cnt / tx_drop_cnt 字段上报，验证落地抖动时 PWM 是否瞬时归 0 */
static uint16_t Dbg_GetPwm(Motor_HandleTypeDef *m)
{
    if (m == 0 || m->pwm_tim == 0) return 0;
    switch (m->pwm_channel) {
        case TIM_Channel_1: return (uint16_t)m->pwm_tim->CCR1;
        case TIM_Channel_2: return (uint16_t)m->pwm_tim->CCR2;
        case TIM_Channel_3: return (uint16_t)m->pwm_tim->CCR3;
        case TIM_Channel_4: return (uint16_t)m->pwm_tim->CCR4;
        default: return 0;
    }
}

void Motor_Control_Update(void)
{
#if OPEN_LOOP_TEST
    // 开环标定模式：控制环不参与，安全监督器仍会运行
    return;
#else
    // 初始化未完成：任何情况下都不允许输出
    if (!s_control_ready)
    {
        Wheel_SafeStop(&wheel_left);
        Wheel_SafeStop(&wheel_right);
        return;
    }

    // 急停 / 失联 / 近障碍 / 传感器过期 / 内部故障：一律绕过 PID
    if (!Chassis_IsRunAllowed())
    {
        // 停车状态下仍需测速：上行帧的轮速为实测值，不可冻结为旧值
        Wheel_UpdateMeasurement(&wheel_left);
        Wheel_UpdateMeasurement(&wheel_right);
        Wheel_SafeStop(&wheel_left);
        Wheel_SafeStop(&wheel_right);
        return;
    }

    // 目标已由安全监督器做过限幅/斜坡/反向保护
    Wheel_Update(&wheel_left,  (float)Chassis_GetSetpointLeft());
    Wheel_Update(&wheel_right, (float)Chassis_GetSetpointRight());
#endif
}

/**
 * @brief  读取 IMU 姿态角（刷新文件级静态数据 imu）
 * @retval 1 有新数据；0 无新数据
 * @note   超时/错误只打印告警，不阻塞；过期数据由 flags(IMU_STALE) 上报
 */
static uint8_t ReadIMU(void)
{
    return BNO085_GetData(&imu);
}

/**
 * @brief  RDK X5 通信任务（主循环调用）
 *         - 每轮都取下行帧交给安全监督器（漏掉即被判失联 -> 安全停车，有意设计）
 *         - 上行按 COMM_UP_PERIOD_TICKS 节流（默认 100Hz）
 *         安全判定不在主循环：主循环卡住时 Chassis_Update() 会在超时窗口内独立停车。
 */
static void Comm_Task(void)
{
    static uint32_t last_tick = 0;                     // 上次发送的系统节拍
    static uint32_t us_round_last[US_COUNT] = {0};     // 上次看到的超声波轮次
    static uint32_t us_stamp[US_COUNT] = {0};          // 该轮次对应的时刻(tick)
    static uint32_t s_down_frames = 0;
    Comm_DownCmd_t  cmd;
    Chassis_Stats_t cs;
    Comm_Stats_t    st;
    GPS_Data_t     *gps;
    uint8_t  i;
    uint32_t age;
    uint32_t now = time_ms;

    // ---- 下行：把每一帧合法命令交给安全监督器 ----
    if (Comm_GetDown(&cmd))
    {
        s_down_frames++;
        Chassis_OnDownlink(&cmd);
    }

    // ---- 超声波数据年龄：轮次变化 => 有新数据 ----
    for (i = 0; i < US_COUNT; i++)
    {
        uint32_t r = Ultrasonic_GetRoundCount(i);
        if (r != us_round_last[i])
        {
            us_round_last[i] = r;
            us_stamp[i] = now;
        }
    }
    age = 0;
    for (i = 0; i < US_COUNT; i++)
    {
        uint32_t a = now - us_stamp[i];
        if (a > age) age = a;                          // 取最旧一路
    }

    // ---- 上行节流 ----
    if ((uint32_t)(now - last_tick) < COMM_UP_PERIOD_TICKS) return;
    last_tick = now;

    // ---- 装配上行帧 ----
    Chassis_GetStats(&cs);
    Comm_GetStats(&st);

    comm_up.t_ms        = now * CTRL_TICK_MS;                                   // tick -> ms
    comm_up.state       = (uint8_t)Chassis_GetState();
    comm_up.flags       = Chassis_GetFlags();
    comm_up.speed_left  = (int32_t)WHEEL_COUNTS_TO_MMPS(Wheel_GetSpeed(&wheel_left));
    comm_up.speed_right = (int32_t)WHEEL_COUNTS_TO_MMPS(Wheel_GetSpeed(&wheel_right));
    // FW-3：IMU 由 SensorTask 更新，这里跨任务读取要临界区快照（防 float 撕裂）
    {
        float yaw_s, pitch_s, roll_s;
        taskENTER_CRITICAL();
        yaw_s   = imu.yaw;
        pitch_s = imu.pitch;
        roll_s  = imu.roll;
        taskEXIT_CRITICAL();
        comm_up.yaw   = (int16_t)(yaw_s   * 100.0f);   // 度 -> 0.01°
        comm_up.pitch = (int16_t)(pitch_s * 100.0f);
        comm_up.roll  = (int16_t)(roll_s  * 100.0f);
    }
    comm_up.us_left     = Ultrasonic_GetDistance(US_LEFT);
    comm_up.us_center   = Ultrasonic_GetDistance(US_CENTER);
    comm_up.us_right    = Ultrasonic_GetDistance(US_RIGHT);
    comm_up.us_age      = (age > 254u) ? 0xFFu : (uint8_t)age;   // 单位 10ms，0xFF=从未更新
    comm_up.fault_code  = Chassis_GetFaultCode();
    comm_up.reset_reason= (uint8_t)FaultLog_GetResetReason();
    comm_up.imu_age     = ((now - BNO085_GetLastTick()) > 254u)
                        ? 0xFFu : (uint8_t)(now - BNO085_GetLastTick());
    comm_up.rx_err_cnt  = Dbg_GetPwm(&motor_left);   /* TODO 临时诊断：左 PWM */
    comm_up.tx_drop_cnt = Dbg_GetPwm(&motor_right);  /* TODO 临时诊断：右 PWM */
    (void)st;
    comm_up.batt_mv     = Power_IsBattStale() ? 0u : Power_GetBattMv();  // FW-5：过期上报 0
    comm_up.batt_pct    = Power_IsBattStale() ? 0xFFu : Power_GetBattPercent();  // FW-5：过期=0xFF

    // FW-4：GPS 由 SensorTask 更新，fix 与经纬度须同一时刻快照
    {
        GPS_Data_t snap;
        uint8_t    ok = 0u;
        taskENTER_CRITICAL();
        gps = GPS_GetData();
        if (gps != 0 && gps->data_valid) {
            snap = *gps;
            ok = 1u;
        }
        taskEXIT_CRITICAL();
        if (ok)
        {
            comm_up.gps_fix   = snap.fix;
            comm_up.gps_sat   = snap.sat_num;
            comm_up.longitude = snap.longitude;
            comm_up.latitude  = snap.latitude;
            comm_up.altitude  = snap.altitude;
        }
        else
        {
            comm_up.gps_fix   = 0;
            comm_up.gps_sat   = 0;
            comm_up.longitude = 0.0f;
            comm_up.latitude  = 0.0f;
            comm_up.altitude  = 0.0f;
        }
    }

    Comm_SendUp(&comm_up);      // 非阻塞：整帧原子入环形缓冲，TX 中断发出
}

/**
 * @brief  串口控制台命令（USART1 调试口，行尾 \\r\\n 触发）
 *         这是"没有上位机时也能立刻安全停车"的软件通道：
 *           E = 急停锁存   R = 解除急停/故障锁存
 *           S = 打印状态   C = 打印性能/栈统计
 */
static void Console_Task(void)
{
    char line[48];

    if (!UART_GetConsoleLine(line, (uint16_t)sizeof(line))) return;

    switch (line[0])
    {
        case 'E': case 'e':
            Chassis_RequestEstop();
            printf("[CMD] ESTOP latched (send 'R' to clear)\r\n");
            break;

        case 'R': case 'r':
            Chassis_ClearEstop();
            Chassis_ClearFault();
            printf("[CMD] estop/fault cleared\r\n");
            break;

        case 'S': case 's':
            Debug_PrintStatus();
            break;

        case 'C': case 'c':
            Debug_PrintPerf();
            break;

        case 'T': case 't':
        {
            uint8_t f = Comm_SelfTest();
            printf("[CMD] comm selftest %s (fail mask:0x%02X)\r\n",
                   (f == 0u) ? "PASS" : "FAIL", (unsigned)f);
            break;
        }

        default:
            printf("[CMD] E=estop R=clear S=status C=perf T=selftest\r\n");
            break;
    }
}

/**
 * @brief  状态快照打印（非阻塞）
 */
void Debug_PrintStatus(void)
{
    Chassis_Stats_t cs;
    Comm_Stats_t    st;
    Ultrasonic_Stats_t us;
    GPS_Data_t *g;
    uint32_t imu_age;
    uint8_t  i;

    Chassis_GetStats(&cs);
    Comm_GetStats(&st);
    Ultrasonic_GetStats(&us);
    g = GPS_GetData();
    imu_age = time_ms - BNO085_GetLastTick();

    printf("STATE %s  flags:0x%02X  link:%d  cmd_left:%d  us_min:%dcm  us_blind:%d\r\n",
           Chassis_StateToString(Chassis_GetState()), Chassis_GetFlags(),
           (int)cs.link_alive, (int)cs.cmd_ticks_left, (int)cs.us_min_cm, (int)cs.us_blind);
    printf("SET   spL:%ld  spR:%ld (counts/s)  measL:%.0f  measR:%.0f\r\n",
           (long)Chassis_GetSetpointLeft(), (long)Chassis_GetSetpointRight(),
           (double)Wheel_GetSpeed(&wheel_left), (double)Wheel_GetSpeed(&wheel_right));
    printf("ENC   L:%ld  R:%ld\r\n",
           (long)motor_left.encoder_count, (long)motor_right.encoder_count);
    printf("ENCR  T3:%lu  T2:%lu  (raw CNT)\r\n",
           (unsigned long)TIM_GetCounter(ENC_LEFT_TIM),
           (unsigned long)TIM_GetCounter(ENC_RIGHT_TIM));
    printf("IMU   yaw:%.2f pitch:%.2f roll:%.2f  age:%lu tick  frames:%lu\r\n",
           (double)imu.yaw, (double)imu.pitch, (double)imu.roll,
           (unsigned long)imu_age, (unsigned long)BNO085_GetFrameCount());
    printf("US    ");
    for (i = 0; i < US_COUNT; i++) {
        printf("%d:%dcm(tmo:%lu bad:%lu) ", (int)i, (int)us.distance_cm[i],
               (unsigned long)us.timeout_count[i], (unsigned long)us.bad_pulse_count[i]);
    }
    printf(" resync:%lu\r\n", (unsigned long)us.resync_count);
    printf("GPS   fix:%d sat:%d valid:%d  age:%lu tick\r\n",
           (int)g->fix, (int)g->sat_num, (int)g->data_valid,
           (unsigned long)(time_ms - GPS_GetLastFixTick()));
    {
        uint16_t mv  = Power_GetBattMv();
        uint8_t  pct = Power_GetBattPercent();
        uint16_t raw = Power_GetBattRaw();
        printf("PWR   batt:");
        if (mv == 0u)                                  printf("--");
        else if (pct == BATT_PCT_UNKNOWN)              printf("%umV (?%%)", (unsigned)mv);
        else                                           printf("%umV (%u%%)", (unsigned)mv, (unsigned)pct);
        // raw: ADC 原始码；pin: 反算到 PA4 的电压(mV)，用于核对 1/11 分压与 VREF
        printf("  raw:%u pin:%lumV", (unsigned)raw,
               (unsigned)((uint32_t)raw * (uint32_t)BATT_VREF_MV / 4095u));
        printf("  low:%d  gps_pwr:%d\r\n",
               (int)Power_IsBattLow(), (int)Power_GpsIsOn());
    }
    printf("COMM  tx:%lu drop:%lu | rx_ok:%lu crc:%lu len:%lu type:%lu tail:%lu tmo:%lu ovr:%lu uart:%lu peak:%lu\r\n",
           (unsigned long)st.tx_frames, (unsigned long)st.tx_frame_drop,
           (unsigned long)st.rx_ok, (unsigned long)st.rx_crc_err, (unsigned long)st.rx_len_err,
           (unsigned long)st.rx_type_err, (unsigned long)st.rx_tail_err,
           (unsigned long)st.rx_timeout, (unsigned long)st.rx_overrun,
           (unsigned long)st.rx_uart_err, (unsigned long)st.rx_ring_peak);
    printf("ERR   uart1:%lu uart5:%lu uart6:%lu  dbg_drop:%lu\r\n",
           (unsigned long)g_uart1_err, (unsigned long)g_uart5_err,
           (unsigned long)g_uart6_err, (unsigned long)UART_GetDbgDropCount());
    printf("--------------------------------------\r\n");
}

/**
 * @brief  性能与栈水位打印（步骤 7 的观测入口）
 */
void Debug_PrintPerf(void)
{
    uint32_t expect_us = (uint32_t)(CTRL_TICK_MS * 1000u);

    printf("TICK  measured:%luns (%lums)  expect:%luns  ticks:%lu\r\n",
           (unsigned long)Timer_GetMeasuredTickNs(),
           (unsigned long)Timer_GetMeasuredTickMs(),
           (unsigned long)(expect_us * 1000u),
           (unsigned long)Timer_GetMeasuredTickCount());
    printf("ISR   TIM6:%lu/%luus  TIM4:%luus  U2:%luus  U1:%luus  U5:%luus  U6:%luus\r\n",
           (unsigned long)Perf_CyclesToUs(Perf_GetIsrLastCycles(PERF_ID_TIM6)),
           (unsigned long)Perf_CyclesToUs(Perf_GetIsrMaxCycles(PERF_ID_TIM6)),
           (unsigned long)Perf_CyclesToUs(Perf_GetIsrMaxCycles(PERF_ID_TIM4)),
           (unsigned long)Perf_CyclesToUs(Perf_GetIsrMaxCycles(PERF_ID_USART2)),
           (unsigned long)Perf_CyclesToUs(Perf_GetIsrMaxCycles(PERF_ID_USART1)),
           (unsigned long)Perf_CyclesToUs(Perf_GetIsrMaxCycles(PERF_ID_UART5)),
           (unsigned long)Perf_CyclesToUs(Perf_GetIsrMaxCycles(PERF_ID_USART6)));
    printf("ISR   overrun TIM6:%lu TIM4:%lu U2:%lu\r\n",
           (unsigned long)Perf_GetIsrOverrunCount(PERF_ID_TIM6),
           (unsigned long)Perf_GetIsrOverrunCount(PERF_ID_TIM4),
           (unsigned long)Perf_GetIsrOverrunCount(PERF_ID_USART2));
    printf("STACK used:%lu / %lu bytes (free:%lu, at_risk:%d)\r\n",
           (unsigned long)Perf_StackUsedBytes(), (unsigned long)Perf_StackSizeBytes(),
           (unsigned long)Perf_StackFreeBytes(), (int)Perf_StackIsAtRisk());
    printf("WDG   enabled:%d  reset_reason:%s\r\n",
           (int)Watchdog_IsEnabled(), FaultLog_ResetReasonToString(FaultLog_GetResetReason()));
    printf("LOOP  stall_cnt:%lu  stall_max:%lums\r\n",
           (unsigned long)FaultLog_GetLoopStallCount(),
           (unsigned long)FaultLog_GetLoopStallMaxMs());
    printf("--------------------------------------\r\n");
}

// ============================================================
//  App 侧 OTA 控制（只处理 ENTER/QUERY；具体擦写由 Bootloader 做）
// ============================================================
static uint32_t App_OtaVersion(void)
{
    OtaMeta_t m;

    if (!OtaMeta_Load(&m)) {
        return 0u;
    }
    if (OtaSlot_IsImageValid(&m, APP_IMAGE_SLOT)) {
        return m.slot[APP_IMAGE_SLOT].version;
    }
    return OtaMeta_SlotVersion(&m, m.active_slot);
}

static void App_OtaHandleCtrl(const OtaCtrl_t *c)
{
    if (c == 0) {
        return;
    }
    if (c->op == OTA_OP_QUERY) {
        Comm_SendOtaUp(OTA_OP_QUERY, OTA_STATUS_OK,
                       (uint32_t)APP_IMAGE_SLOT, App_OtaVersion());
        return;
    }
    if (c->op == OTA_OP_ENTER) {
        // 先锁存急停/安全停车，等控制拍把 PWM 关掉后再回复并复位
        Chassis_RequestEstop();
        vTaskDelay(pdMS_TO_TICKS(30));
        Comm_SendOtaUp(OTA_OP_ENTER, OTA_STATUS_OK,
                       (uint32_t)APP_IMAGE_SLOT, App_OtaVersion());
        Comm_WaitTxIdle(200u);
        OtaRtc_RequestBoot();
        NVIC_SystemReset();
        for (;;) { __asm volatile("nop"); }
    }
    Comm_SendOtaUp(c->op, OTA_STATUS_BAD_CMD, 0u, 0u);
}

void Robot_CommTask(void)
{
    static uint8_t s_ota_confirm = 0u;

    for (;;) {
        OtaCtrl_t octrl;

        Comm_Poll();
        Console_Task();
        if (Comm_GetOtaCtrl(&octrl)) {
            App_OtaHandleCtrl(&octrl);
        }
        // 稳定运行 5s（500 个 10ms tick）后置 RTC 确认标志，供 Bootloader
        // 在下次复位时把 pending 槽正式提升为 active；崩溃/看门狗复位前
        // 写不到这个标志，Bootloader 就会自动回滚旧槽。
        if (!s_ota_confirm && time_ms >= 500u) {
            s_ota_confirm = 1u;
            OtaRtc_SetConfirmed();
        }
        Comm_Task();
        s_hb_comm++;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void Robot_SensorTask(void)
{
    for (;;) {
        Ultrasonic_Update();
        ReadIMU();
        GPS_Process();
        Power_Update();
        s_hb_sensor++;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

void Robot_DiagnosticTask(void)
{
    for (;;) {
        Debug_PrintStatus();
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

void Robot_HealthTask(void)
{
    for (;;) {
        Watchdog_LoopPass();
        s_hb_health++;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void Funcation(void)
{
#if OPEN_LOOP_TEST
    // ===== 开环测试模式（仅限台架标定）=====
    // 注意：该模式会跳过整个安全监督器，禁止在装车/带负载情况下使用。
    // 看门狗仍保持运行，因此此处必须继续喂狗。
    Motor_SetDirection(&motor_left, OPEN_LOOP_LEFT_DIR);
    Motor_SetDirection(&motor_right, OPEN_LOOP_RIGHT_DIR);
    Motor_SetPWM(&motor_left, OPEN_LOOP_PWM);
    Motor_SetPWM(&motor_right, OPEN_LOOP_PWM);

    printf("[WARN] OPEN_LOOP_TEST=1: safety supervisor bypassed!\n");

    while (1)
    {
        Motor_UpdateEncoder(&motor_left);
        Motor_UpdateEncoder(&motor_right);
        Console_Task();              // 保留一个可立即停车的通道
        printf("L:%ld  R:%ld  rawT3:%lu T2:%lu\r\n",
               (long)motor_left.encoder_count, (long)motor_right.encoder_count,
               (unsigned long)TIM_GetCounter(ENC_LEFT_TIM),
               (unsigned long)TIM_GetCounter(ENC_RIGHT_TIM));
        Watchdog_LoopPass();         // 保持看门狗
        vTaskDelay(pdMS_TO_TICKS(500));
    }
#else
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
#endif
}
