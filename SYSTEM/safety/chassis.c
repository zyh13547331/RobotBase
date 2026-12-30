#include "chassis.h"
#include "ultrasonic.h"
#include "bno085.h"
#include "fault_log.h"
#include <string.h>

// ============================================================
//  底盘安全监督器实现
//  全部在一个 100Hz 的有界循环里完成，不阻塞、不等待外设。
// ============================================================

// ---- 命令快照（主循环写、TIM6 中断读）----
// 写入侧用极短的关中断临界区保证中断看到的一定是完整命令；
// 读侧不需要任何保护。
typedef struct {
    Comm_DownCmd_t cmd;
    uint32_t       tick;        // 该命令的到达节拍
    uint16_t       ttl_ticks;   // 该命令的有效期
} CmdSnapshot_t;

static CmdSnapshot_t      s_cmd;
static volatile uint8_t   s_link_ever_ok = 0;
static volatile uint16_t  s_last_seq     = 0;
static volatile uint8_t   s_have_cmd     = 0;

static WheelCtrl_t *s_wheel_l = 0;
static WheelCtrl_t *s_wheel_r = 0;

// ---- 状态 ----
static volatile ChassisState_t s_state         = CHASSIS_BOOT;
static volatile uint8_t        s_flags         = 0;
static volatile uint8_t        s_fault_latched = 0;
static volatile uint8_t        s_fault_code    = 0;
static volatile uint8_t        s_estop_latched = 0;
static volatile int32_t        s_sp_l          = 0;
static volatile int32_t        s_sp_r          = 0;

// ---- 内部连续量（仅中断上下文访问）----
static float s_ramp_l = 0.0f;
static float s_ramp_r = 0.0f;
static float s_step_up = 0.0f;
static float s_step_dn = 0.0f;

#if CHASSIS_US_LIMIT_ENABLE
static uint16_t s_us_stop_cnt  = 0;
static uint16_t s_us_clear_cnt = 0;
#endif
static uint8_t  s_obstacle     = 0;

// 三路超声连续无有效回波的拍数（见 chassis.h CHASSIS_US_BLIND_*）
static uint16_t s_us_blind_cnt = 0;

static Chassis_Stats_t s_stats;

// ============================================================
//  内部小工具
// ============================================================
static int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static float ramp_toward(float cur, float target, float step_up, float step_dn) {
    float cur_mag;
    float target_mag;
    float d;
    float step;

    // 改变方向必须先经过零点，然后才能向相反方向加速。
    if (((cur > 0.0f) && (target < 0.0f)) ||
        ((cur < 0.0f) && (target > 0.0f))) {
        target = 0.0f;
    }

    cur_mag = (cur < 0.0f) ? -cur : cur;
    target_mag = (target < 0.0f) ? -target : target;
    d = target - cur;
    if (d == 0.0f) return cur;

    // 按速度幅值（大小）选择速率，而不是按带符号的数值方向：
    // 越过零点后，反向指令属于加速，即使它的数值正在减小。
    step = (target_mag < cur_mag) ? step_dn : step_up;
    if (d > step) return cur + step;
    if (d < -step) return cur - step;
    return target;
}

// 会导致"不允许运动"的故障码：异常/看门狗/栈/断言
static uint8_t fault_is_blocking(FaultCode_t f) {
    switch (f) {
        case FAULT_NMI:
        case FAULT_HARDFAULT:
        case FAULT_MEMMANAGE:
        case FAULT_BUSFAULT:
        case FAULT_USAGEFAULT:
        case FAULT_STACK:
        case FAULT_ASSERT:
        case FAULT_IWDG_RESET:
            return 1u;
        default:
            return 0u;
    }
}

// ============================================================
//  生命周期
// ============================================================
void Chassis_Init(WheelCtrl_t *left, WheelCtrl_t *right) {
    FaultCode_t f;

    s_wheel_l = left;
    s_wheel_r = right;

    memset(&s_cmd, 0, sizeof(s_cmd));
    s_link_ever_ok = 0;
    s_last_seq     = 0;
    s_have_cmd     = 0;

    s_ramp_l = 0.0f;
    s_ramp_r = 0.0f;
#if CHASSIS_US_LIMIT_ENABLE
    s_us_stop_cnt  = 0;
    s_us_clear_cnt = 0;
#endif
    s_obstacle     = 0;
    s_us_blind_cnt = 0;
    s_estop_latched = 0;
    s_fault_latched = 0;
    s_fault_code    = (uint8_t)FAULT_NONE;
    s_sp_l = 0;
    s_sp_r = 0;
    s_state = CHASSIS_BOOT;

    // 斜坡步长：mm/s^2 -> counts/s per tick
    {
        float counts_per_mmps = WHEEL_MMPS_TO_COUNTS(1.0f);
        s_step_up = (float)CHASSIS_ACCEL_MMPS2 * counts_per_mmps / (float)CTRL_TICK_HZ;
        s_step_dn = (float)CHASSIS_DECEL_MMPS2 * counts_per_mmps / (float)CTRL_TICK_HZ;
    }

    memset(&s_stats, 0, sizeof(s_stats));

    // 上次为异常/看门狗复位则锁存故障，需上位机或控制台显式清除
    f = FaultLog_GetLastFault();
    if (fault_is_blocking(f)) {
        s_fault_latched = 1;
        s_fault_code    = (uint8_t)f;
    }
}

// ============================================================
//  100Hz 安全评估（TIM6 中断上下文）
// ============================================================
void Chassis_Update(void) {
    uint32_t now = time_ms;
    uint32_t i;
    uint32_t newest_round_tick = 0;
    uint32_t cmd_age;
    uint16_t us_min = 0xFFFFu;
    uint8_t  us_valid = 0;
    uint8_t  us_stale;
    uint8_t  us_blind;
    uint8_t  imu_stale;
    uint8_t  link_alive;
    uint8_t  cmd_in_force;
    uint8_t  flags = 0;
    int32_t  want_l = 0;
    int32_t  want_r = 0;
    ChassisState_t st;
    float    meas_l;
    float    meas_r;

    // ---- 1. 命令快照（写入侧已保证完整性）----
    cmd_age = now - s_cmd.tick;

    // ---- 2. 传感器状态：只读不消费 ----
    for (i = 0; i < (uint32_t)US_COUNT; i++) {
        uint16_t d = Ultrasonic_GetDistance((uint8_t)i);
        uint32_t t = Ultrasonic_GetLastRoundTick((uint8_t)i);
        if (d != 0xFFFFu) {
            us_valid = 1u;
            if (d < us_min) us_min = d;
        }
        if (t > newest_round_tick) newest_round_tick = t;
    }
    us_stale  = ((now - newest_round_tick) > (uint32_t)CHASSIS_US_STALE_TICKS) ? 1u : 0u;
    imu_stale = ((now - BNO085_GetLastTick())   > (uint32_t)CHASSIS_IMU_STALE_TICKS) ? 1u : 0u;

    // ---- 2b. 超声"全体无回波"判定 ----
    // 仅当轮次正常推进却三路均无有效距离时累积，任一路恢复即清零。
    // 与 us_stale 互补：us_stale 判"驱动/定时器停止"，us_blind 判"能采样但看不见"。
    // 始终统计并上报；是否据此锁死运动由 CHASSIS_US_BLIND_REQUIRE 决定。
    if (us_valid) {
        s_us_blind_cnt = 0;
    } else if (s_us_blind_cnt < 0xFFFFu) {
        s_us_blind_cnt++;
    }
    us_blind = (s_us_blind_cnt >= (uint16_t)CHASSIS_US_BLIND_TICKS) ? 1u : 0u;

    // ---- 3. 链路与命令有效期 ----
    link_alive = (s_link_ever_ok && (cmd_age <= (uint32_t)CHASSIS_LINK_TIMEOUT_TICKS)) ? 1u : 0u;
    if (s_have_cmd && (cmd_age < (uint32_t)s_cmd.ttl_ticks)) {
        cmd_in_force = 1u;
    } else {
        cmd_in_force = 0u;
    }

    // ---- 4. 近障碍判定（去抖 + 迟滞）----
    // 无回波(0xFFFF)视为无障碍；传感器失效由 us_stale / us_blind 单独判定
#if CHASSIS_US_LIMIT_ENABLE
    if (us_valid && us_min <= (uint16_t)CHASSIS_US_STOP_CM) {
        if (s_us_stop_cnt < 0xFFFFu) s_us_stop_cnt++;
        s_us_clear_cnt = 0;
        if (s_us_stop_cnt >= (uint16_t)CHASSIS_US_STOP_DEBOUNCE_TICKS) {
            if (!s_obstacle) s_stats.obstacle_count++;
            s_obstacle = 1u;
        }
    } else {
        s_us_stop_cnt = 0;
        // 幅值迟滞带 (STOP, STOP+HYST]：读数不够远，视为"未确认清障"——
        // 清障计数清零并保持当前状态，避免卡在阈值上时 RUN/OBSTACLE 抖动。
        // 三路全无回波（us_valid==0）视为开阔地，允许清障。
        if (us_valid && us_min <= (uint16_t)(CHASSIS_US_STOP_CM + CHASSIS_US_HYST_CM)) {
            s_us_clear_cnt = 0;
        } else {
            if (s_us_clear_cnt < 0xFFFFu) s_us_clear_cnt++;
            if (s_us_clear_cnt >= (uint16_t)CHASSIS_US_CLEAR_DEBOUNCE_TICKS) {
                s_obstacle = 0u;
            }
        }
    }
#endif

    // ---- 5. 状态决策（严格按优先级）----
    if (s_fault_latched) {
        st = CHASSIS_FAULT;
    } else if (s_estop_latched) {
        st = CHASSIS_ESTOP;
    } else if (s_obstacle) {
        st = CHASSIS_OBSTACLE;
    } else if (us_stale && CHASSIS_US_REQUIRE) {
        st = CHASSIS_SENSOR_FAULT;
    } else if (us_blind && CHASSIS_US_BLIND_REQUIRE) {
        st = CHASSIS_SENSOR_FAULT;      // 能采样但三路全无有效距离
    } else if (imu_stale && CHASSIS_IMU_REQUIRE) {
        st = CHASSIS_SENSOR_FAULT;
    } else if (!s_link_ever_ok) {
        st = CHASSIS_BOOT;
    } else if (!link_alive) {
        st = CHASSIS_LINK_LOST;
    } else if (!cmd_in_force) {
        st = CHASSIS_DISABLED;          // 命令超期
    } else if ((s_cmd.cmd.flags & COMM_FLAG_ENABLE) == 0u) {
        st = CHASSIS_DISABLED;          // 明确未使能
    } else {
        st = CHASSIS_RUN;
    }

    // ---- 6. 目标生成（仅 RUN 会给出非零目标）----
    if (st == CHASSIS_RUN) {
        want_l = s_cmd.cmd.target_left;
        want_r = s_cmd.cmd.target_right;

#if CHASSIS_US_LIMIT_ENABLE
        // 慢速区线性限速：SLOW 处 = 100%，STOP 处 = 0%
        if (us_valid && us_min < (uint16_t)CHASSIS_US_SLOW_CM) {
            float scale;
            if (us_min <= (uint16_t)CHASSIS_US_STOP_CM) {
                scale = 0.0f;
            } else {
                scale = (float)(us_min - (uint16_t)CHASSIS_US_STOP_CM)
                      / (float)((uint16_t)CHASSIS_US_SLOW_CM - (uint16_t)CHASSIS_US_STOP_CM);
            }
            want_l = (int32_t)((float)want_l * scale);
            want_r = (int32_t)((float)want_r * scale);
        }
#endif

        // 上限裁剪
        want_l = clamp_i32(want_l, -(int32_t)CHASSIS_MAX_WHEEL_MMPS, (int32_t)CHASSIS_MAX_WHEEL_MMPS);
        want_r = clamp_i32(want_r, -(int32_t)CHASSIS_MAX_WHEEL_MMPS, (int32_t)CHASSIS_MAX_WHEEL_MMPS);

#if (CHASSIS_PIVOT_MODE != 0)
        // 原地转向保护：仅当左右目标符号相反（真正的 pivot，含倒车原地转）。
        // 单侧为 0 的普通差速转弯不在此列，不受影响。
        if (((want_l > 0) && (want_r < 0)) || ((want_l < 0) && (want_r > 0))) {
#if (CHASSIS_PIVOT_MODE == 2)
            want_l = 0;
            want_r = 0;
#else
            // 两轮缩同一比例 -> 转向中心不变，只是慢下来
            {
                float k = (float)CHASSIS_PIVOT_SCALE * 0.01f;
                want_l = (int32_t)((float)want_l * k);
                want_r = (int32_t)((float)want_r * k);
            }
#endif
        }
#endif

#if CHASSIS_REVERSE_GUARD
        // 反向保护：目标方向与车轮当前转向相反、且车轮还在明显转动时，
        // 把目标钳到 0，等车轮先慢下来，避免"反向制动/反向驱动"
        meas_l = WHEEL_COUNTS_TO_MMPS(Wheel_GetSpeed(s_wheel_l));
        meas_r = WHEEL_COUNTS_TO_MMPS(Wheel_GetSpeed(s_wheel_r));
        {
            float eps = (float)CHASSIS_REVERSE_EPS_MMPS;
            if ((want_l < 0) && (meas_l >  eps)) want_l = 0;
            if ((want_l > 0) && (meas_l < -eps)) want_l = 0;
            if ((want_r < 0) && (meas_r >  eps)) want_r = 0;
            if ((want_r > 0) && (meas_r < -eps)) want_r = 0;
        }
#endif

        // ---- 7. 斜坡 ----
        s_ramp_l = ramp_toward(s_ramp_l, WHEEL_MMPS_TO_COUNTS(want_l), s_step_up, s_step_dn);
        s_ramp_r = ramp_toward(s_ramp_r, WHEEL_MMPS_TO_COUNTS(want_r), s_step_up, s_step_dn);
    } else {
        // 非 RUN：立即归零，实际关断由控制层调用 Wheel_SafeStop() 完成
        s_ramp_l = 0.0f;
        s_ramp_r = 0.0f;
    }

    s_sp_l = (int32_t)s_ramp_l;
    s_sp_r = (int32_t)s_ramp_r;

    // ---- 8. 统计与标志 ----
    if (st != s_state) {
        if (st == CHASSIS_LINK_LOST) s_stats.link_lost_count++;
        s_state = st;
    }

    if (link_alive)            flags |= CHASSIS_FLAG_LINK_OK;
    if (st == CHASSIS_RUN)     flags |= CHASSIS_FLAG_MOTION_EN;
    if (s_estop_latched)       flags |= CHASSIS_FLAG_ESTOP;
    if (s_obstacle)            flags |= CHASSIS_FLAG_OBSTACLE;
    if (imu_stale)             flags |= CHASSIS_FLAG_IMU_STALE;
    if (us_stale)              flags |= CHASSIS_FLAG_US_STALE;
    if (s_fault_latched)       flags |= CHASSIS_FLAG_FAULT;
    if (!cmd_in_force)         flags |= CHASSIS_FLAG_CMD_EXPIRED;
    s_flags = flags;

    s_stats.state          = (uint8_t)st;
    s_stats.flags          = flags;
    s_stats.us_min_cm      = us_min;
    s_stats.link_alive     = link_alive;
    s_stats.us_blind       = us_blind;
    s_stats.cmd_ticks_left = (cmd_age < (uint32_t)s_cmd.ttl_ticks)
                           ? (uint8_t)((uint32_t)s_cmd.ttl_ticks - cmd_age) : 0u;
}

// ============================================================
//  查询
// ============================================================
ChassisState_t Chassis_GetState(void)             { return s_state; }
uint8_t        Chassis_GetFlags(void)             { return s_flags; }
uint8_t        Chassis_IsRunAllowed(void)         { return (s_state == CHASSIS_RUN) ? 1u : 0u; }
int32_t        Chassis_GetSetpointLeft(void)      { return s_sp_l; }
int32_t        Chassis_GetSetpointRight(void)     { return s_sp_r; }
uint8_t        Chassis_IsFaultLatched(void)       { return s_fault_latched; }
uint8_t        Chassis_GetFaultCode(void)         { return s_fault_code; }
uint8_t        Chassis_IsEstopLatched(void)       { return s_estop_latched; }

void Chassis_GetStats(Chassis_Stats_t *st) {
    if (st) *st = s_stats;
}

const char* Chassis_StateToString(ChassisState_t st) {
    switch (st) {
        case CHASSIS_BOOT:         return "BOOT";
        case CHASSIS_DISABLED:     return "DISABLED";
        case CHASSIS_RUN:          return "RUN";
        case CHASSIS_LINK_LOST:    return "LINK_LOST";
        case CHASSIS_ESTOP:        return "ESTOP";
        case CHASSIS_OBSTACLE:     return "OBSTACLE";
        case CHASSIS_SENSOR_FAULT: return "SENSOR_FAULT";
        case CHASSIS_FAULT:        return "FAULT";
        default:                   return "?";
    }
}

// ============================================================
//  输入
// ============================================================
void Chassis_OnDownlink(const Comm_DownCmd_t *cmd) {
    uint32_t primask;
    uint32_t now;
    uint16_t ttl;
    int32_t  l;
    int32_t  r;
    uint8_t  clear_fault_log = 0u;      // RTC 后备寄存器写较慢，放到临界区外执行

    if (cmd == 0) return;

    now = time_ms;

    // 极短临界区：中断侧会直接读 s_cmd，必须保证它永远看到完整的一帧
    primask = __get_PRIMASK();
    __disable_irq();

    // 只要收到合法帧就算链路存活（含重复帧）
    s_link_ever_ok = 1u;
    s_cmd.tick     = now;

    // 重复帧/回退帧：只刷新链路存活，不重复执行命令
    if (!s_have_cmd || CommSeq_IsNewer(s_last_seq, cmd->seq)) {
        s_last_seq = cmd->seq;
        s_have_cmd = 1u;

        // 解除类命令
        if ((cmd->flags & COMM_FLAG_CLEAR_ESTOP) != 0u) {
            s_estop_latched = 0u;
        }
        if ((cmd->flags & COMM_FLAG_CLEAR_FAULT) != 0u) {
            s_fault_latched = 0u;
            s_fault_code    = (uint8_t)FAULT_NONE;
            // 只置标志：FaultLog_ClearFault() 要写多个 RTC 后备寄存器，
            // 在关中断区间内执行会拉长控制拍与 USART 的最坏延迟
            clear_fault_log = 1u;
        }
        // 锁存类命令
        if ((cmd->flags & COMM_FLAG_ESTOP_LATCH) != 0u) {
            if (!s_estop_latched) s_stats.estop_count++;
            s_estop_latched = 1u;
        }

        // 目标裁剪：任何合法的"极大速度值"都必须在进入浮点换算前被夹住
        l = clamp_i32(cmd->target_left,  -(int32_t)CHASSIS_MAX_CMD_MMPS, (int32_t)CHASSIS_MAX_CMD_MMPS);
        r = clamp_i32(cmd->target_right, -(int32_t)CHASSIS_MAX_CMD_MMPS, (int32_t)CHASSIS_MAX_CMD_MMPS);
        l = clamp_i32(l, -(int32_t)CHASSIS_MAX_WHEEL_MMPS, (int32_t)CHASSIS_MAX_WHEEL_MMPS);
        r = clamp_i32(r, -(int32_t)CHASSIS_MAX_WHEEL_MMPS, (int32_t)CHASSIS_MAX_WHEEL_MMPS);

        s_cmd.cmd.seq          = cmd->seq;
        s_cmd.cmd.flags        = cmd->flags;
        s_cmd.cmd.target_left  = l;
        s_cmd.cmd.target_right = r;

        // 命令有效期：0 = 默认值；并做上下限裁剪，防止"永不超期"
        ttl = (cmd->ttl_10ms != 0u) ? (uint16_t)cmd->ttl_10ms : (uint16_t)COMM_DEFAULT_CMD_TTL_TICKS;
        if (ttl < (uint16_t)COMM_MIN_CMD_TTL_TICKS) ttl = (uint16_t)COMM_MIN_CMD_TTL_TICKS;
        if (ttl > (uint16_t)COMM_MAX_CMD_TTL_TICKS) ttl = (uint16_t)COMM_MAX_CMD_TTL_TICKS;
        // 快照存裁剪后的有效期，与 ttl_ticks 保持一致
        s_cmd.cmd.ttl_10ms = (uint8_t)ttl;
        s_cmd.ttl_ticks    = ttl;

        if (s_state != CHASSIS_RUN && (cmd->flags & COMM_FLAG_ENABLE) != 0u) {
            s_stats.blocked_cmd_count++;
        }
    }

    if (!primask) {
        __enable_irq();
    }

    // 中断已恢复：此时再做较慢的 RTC 后备寄存器写，不拖长临界区
    if (clear_fault_log) {
        FaultLog_ClearFault();
    }
}

void Chassis_RequestEstop(void) {
    if (!s_estop_latched) s_stats.estop_count++;
    s_estop_latched = 1u;
}

void Chassis_ClearEstop(void) {
    s_estop_latched = 0u;
}

void Chassis_LatchFault(uint8_t code) {
    s_fault_code    = code;
    s_fault_latched = 1u;
    // 异常处理已用 FaultLog_Record 记过带 PC/LR/CFSR 的现场，
    // 此处仅在故障码不同时补记，避免覆盖原有现场
    if ((uint8_t)FaultLog_GetLastFault() != code) {
        FaultLog_Record((FaultCode_t)code, 0u, 0u, 0u);
    }
}

void Chassis_ClearFault(void) {
    s_fault_latched = 0u;
    s_fault_code    = (uint8_t)FAULT_NONE;
    FaultLog_ClearFault();
}
