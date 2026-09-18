#include "fault_log.h"
#include "timer_config.h"   // time_ms

// ============================================================
//  故障记录 / 复位原因 / IWDG 实现
// ============================================================

// 后备寄存器分配（RTC_BKP_DR0..7）
#define BKP_MAGIC           0u
#define BKP_LAST_FAULT      1u
#define BKP_LAST_PC         2u
#define BKP_LAST_LR         3u
#define BKP_LAST_CFSR       4u
#define BKP_FAULT_COUNT     5u
#define BKP_BOOT_COUNT      6u
#define BKP_RESET_REASON    7u

#define FAULTLOG_MAGIC      0x52424F54u   // 'RBOT'

// time_ms 由 TIM6 ISR 递增，用于主循环停滞检测
extern volatile uint32_t time_ms;

// 主循环连续多少次迭代都没有等到 TIM6 节拍推进 => 判定控制节拍停止
// (取 64 次；配合 1ms~10ms 的循环周期，约 60~600ms 内即可判定)
#define WATCHDOG_STALL_LIMIT    64u

static FaultCode_t   s_last_fault   = FAULT_NONE;
static uint32_t      s_last_pc      = 0;
static uint32_t      s_last_lr      = 0;
static uint32_t      s_last_cfsr    = 0;
static uint32_t      s_fault_count  = 0;
static uint32_t      s_boot_count   = 0;
static ResetReason_t s_reset_reason = RESET_REASON_UNKNOWN;
static uint8_t       s_wdg_enabled  = 0;

// 主循环停滞诊断（独立于 FaultLog_Record，原因见 FaultLog_NoteLoopStall 注释）
static uint32_t      s_loop_stall_count  = 0;
static uint32_t      s_loop_stall_max_ms = 0;

// ---------------- 后备域访问 ----------------
static void BKP_Write(uint16_t reg, uint32_t val) {
    RTC_WriteBackupRegister(reg, val);
}

static uint32_t BKP_Read(uint16_t reg) {
    return RTC_ReadBackupRegister(reg);
}

// ---------------- 复位原因 ----------------
static ResetReason_t FaultLog_ReadResetReason(void) {
    // 注意：这些标志读完后必须一起清掉，否则下次复位会残留
    if (RCC_GetFlagStatus(RCC_FLAG_IWDGRST) != RESET) return RESET_REASON_IWDG;
    if (RCC_GetFlagStatus(RCC_FLAG_WWDGRST) != RESET) return RESET_REASON_WWDG;
    if (RCC_GetFlagStatus(RCC_FLAG_SFTRST)  != RESET) return RESET_REASON_SOFTWARE;
    if (RCC_GetFlagStatus(RCC_FLAG_PORRST)  != RESET) return RESET_REASON_POR;
    if (RCC_GetFlagStatus(RCC_FLAG_LPWRRST) != RESET) return RESET_REASON_LOWPOWER;
    return RESET_REASON_UNKNOWN;
}

// ---------------- 初始化 ----------------
// 必须在 main() 早期调用：越早越好，保证看门狗复位等标志不被其它代码清掉
void FaultLog_Init(void) {
    // 后备域写保护解除（RTC_BKPxR 需要 DBP=1）
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_PWR, ENABLE);
    PWR_BackupAccessCmd(ENABLE);

    s_reset_reason = FaultLog_ReadResetReason();
    RCC_ClearFlag();                        // 清掉所有复位标志(RMVF)

    if (BKP_Read(BKP_MAGIC) != FAULTLOG_MAGIC) {
        // 后备域首次使用（真正的冷启动/后备域掉电）：清零所有记录
        BKP_Write(BKP_MAGIC,        FAULTLOG_MAGIC);
        BKP_Write(BKP_LAST_FAULT,   (uint32_t)FAULT_NONE);
        BKP_Write(BKP_LAST_PC,      0u);
        BKP_Write(BKP_LAST_LR,      0u);
        BKP_Write(BKP_LAST_CFSR,    0u);
        BKP_Write(BKP_FAULT_COUNT,  0u);
        BKP_Write(BKP_BOOT_COUNT,   0u);
        BKP_Write(BKP_RESET_REASON, (uint32_t)s_reset_reason);
    }

    s_last_fault  = (FaultCode_t)BKP_Read(BKP_LAST_FAULT);
    s_last_pc     = BKP_Read(BKP_LAST_PC);
    s_last_lr     = BKP_Read(BKP_LAST_LR);
    s_last_cfsr   = BKP_Read(BKP_LAST_CFSR);
    s_fault_count = BKP_Read(BKP_FAULT_COUNT);
    s_boot_count  = BKP_Read(BKP_BOOT_COUNT) + 1u;

    BKP_Write(BKP_BOOT_COUNT,   s_boot_count);
    BKP_Write(BKP_RESET_REASON, (uint32_t)s_reset_reason);

    // 上电时发现上次是看门狗复位 => 记录为故障，由上层决定是否锁存禁止运动
    if (s_reset_reason == RESET_REASON_IWDG) {
        FaultLog_Record(FAULT_IWDG_RESET, 0u, 0u, 0u);
    }
}

// ---------------- 记录故障 ----------------
void FaultLog_Record(FaultCode_t code, uint32_t pc, uint32_t lr, uint32_t cfsr) {
    s_last_fault = code;
    s_last_pc    = pc;
    s_last_lr    = lr;
    s_last_cfsr  = cfsr;
    s_fault_count++;

    BKP_Write(BKP_LAST_FAULT,  (uint32_t)code);
    BKP_Write(BKP_LAST_PC,     pc);
    BKP_Write(BKP_LAST_LR,     lr);
    BKP_Write(BKP_LAST_CFSR,   cfsr);
    BKP_Write(BKP_FAULT_COUNT, s_fault_count);
}

void FaultLog_ClearFault(void) {
    s_last_fault = FAULT_NONE;
    s_last_pc    = 0u;
    s_last_lr    = 0u;
    s_last_cfsr  = 0u;
    BKP_Write(BKP_LAST_FAULT, (uint32_t)FAULT_NONE);
    BKP_Write(BKP_LAST_PC,    0u);
    BKP_Write(BKP_LAST_LR,    0u);
    BKP_Write(BKP_LAST_CFSR,  0u);
}

// 主循环停滞记录。刻意不走 FaultLog_Record 的 (pc,lr,cfsr) 现场字段，原因：
//   1) 停滞是"性能事件"，把时长塞进 PC 字段会让 FaultLog_GetLastPC()
//      返回一个时长，污染真正的异常现场分析；
//   2) 它绝不能覆盖已记录的严重故障。否则后备寄存器里 HardFault/IWDG 等
//      真实原因会被冲成 LOOP_STALL，而 LOOP_STALL 不在 fault_is_blocking()
//      里 —— 下次上电读到的故障不再锁存，"故障后禁止自动恢复运动"被绕过。
// 时长与次数改用独立计数暴露（见 FaultLog_GetLoopStall*）。
void FaultLog_NoteLoopStall(uint32_t elapsed_ms) {
    if (s_loop_stall_count < 0xFFFFFFFFu) s_loop_stall_count++;
    if (elapsed_ms > s_loop_stall_max_ms) s_loop_stall_max_ms = elapsed_ms;

    if (s_last_fault == FAULT_NONE || s_last_fault == FAULT_LOOP_STALL) {
        FaultLog_Record(FAULT_LOOP_STALL, 0u, 0u, 0u);
    }
}

uint32_t FaultLog_GetLoopStallCount(void) { return s_loop_stall_count; }
uint32_t FaultLog_GetLoopStallMaxMs(void) { return s_loop_stall_max_ms; }

FaultCode_t   FaultLog_GetLastFault(void)      { return s_last_fault; }
uint32_t      FaultLog_GetLastPC(void)         { return s_last_pc; }
uint32_t      FaultLog_GetLastLR(void)         { return s_last_lr; }
uint32_t      FaultLog_GetLastCFSR(void)       { return s_last_cfsr; }
uint32_t      FaultLog_GetFaultCount(void)     { return s_fault_count; }
uint32_t      FaultLog_GetBootCount(void)      { return s_boot_count; }
ResetReason_t FaultLog_GetResetReason(void)    { return s_reset_reason; }

const char* FaultLog_CodeToString(FaultCode_t code) {
    switch (code) {
        case FAULT_NONE:        return "NONE";
        case FAULT_NMI:         return "NMI";
        case FAULT_HARDFAULT:   return "HARDFAULT";
        case FAULT_MEMMANAGE:   return "MEMMANAGE";
        case FAULT_BUSFAULT:    return "BUSFAULT";
        case FAULT_USAGEFAULT:  return "USAGEFAULT";
        case FAULT_STACK:       return "STACK";
        case FAULT_ASSERT:      return "ASSERT";
        case FAULT_IWDG_RESET:  return "IWDG_RESET";
        case FAULT_LOOP_STALL:  return "LOOP_STALL";
        case FAULT_SENSOR_LOST: return "SENSOR_LOST";
        default:                return "?";
    }
}

const char* FaultLog_ResetReasonToString(ResetReason_t r) {
    switch (r) {
        case RESET_REASON_POR:      return "POR";
        case RESET_REASON_SOFTWARE: return "SOFTWARE";
        case RESET_REASON_IWDG:     return "IWDG";
        case RESET_REASON_WWDG:     return "WWDG";
        case RESET_REASON_LOWPOWER: return "LOWPOWER";
        default:                    return "UNKNOWN";
    }
}

// ---------------- 独立看门狗 ----------------
void Watchdog_Init(void) {
#if IWDG_ENABLE
    // 注意：IWDG 一旦使能就无法关闭
    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
    // 32kHz/64 = 500Hz，每格 2ms；reload = 500 * IWDG_TIMEOUT_MS / 1000
    // !! 必须先乘后除 !! 写成 (32000/64/1000)*IWDG_TIMEOUT_MS 会被整数截断成 0
    //    （32000/64 = 500；500/1000 = 0），RLR=0 时超时只有约 2ms，
    //    正常主循环都会被反复复位。
    IWDG_SetPrescaler(IWDG_Prescaler_64);
    IWDG_SetReload((uint16_t)((32000u / 64u) * IWDG_TIMEOUT_MS / 1000u));   // = 500 -> 标称 1s
    IWDG_ReloadCounter();
    IWDG_Enable();
    s_wdg_enabled = 1;
#else
    s_wdg_enabled = 0;
#endif
}

uint8_t Watchdog_IsEnabled(void) {
    return s_wdg_enabled;
}

void Watchdog_Refresh(void) {
    if (s_wdg_enabled) {
        IWDG_ReloadCounter();
    }
}

// 主循环健康检查 + 喂狗。
// 关键点：只有"控制节拍还在走"时才喂狗。
//   - 主循环卡死      -> 本函数不被调用      -> IWDG 复位
//   - TIM6 中断已死   -> 节拍不推进          -> 停止喂狗 -> IWDG 复位
//   - TIM1 输出被锁死 -> 复位后引脚回到安全初态
void Watchdog_LoopPass(void) {
    static uint32_t last_tick     = 0u;
    static uint8_t  same_tick_cnt = 0;
    uint32_t now = time_ms;

    if (now == last_tick) {
        // 连续多轮迭代期间控制节拍完全没有推进 => TIM6 中断已死
        same_tick_cnt++;
        if (same_tick_cnt > WATCHDOG_STALL_LIMIT) {
            FaultLog_NoteLoopStall(0u);
            return;                         // 故意不喂狗，交给 IWDG 复位
        }
    } else {
        // 单次迭代跨过的节拍数过多 => 本轮耗时异常（阻塞式等待等）
        uint32_t elapsed_ticks = now - last_tick;
        if (elapsed_ticks > (WATCHDOG_MAX_LOOP_MS / CTRL_TICK_MS)) {
            FaultLog_NoteLoopStall(elapsed_ticks * CTRL_TICK_MS);
        }
        same_tick_cnt = 0;
        last_tick = now;
    }

#if WATCHDOG_REBOOT_ON_LATCHED_FAULT
    if (FaultLog_GetLastFault() != FAULT_NONE) {
        return;                             // 故障未清除则不喂狗
    }
#endif

    Watchdog_Refresh();
}
