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

// time_ms 由 TIM6 ISR 递增，用于主循环停滞检测。
// 定义在 SYSTEM/bsp/bsp_system.c；驱动层不依赖 BSP 头，故在此局部声明。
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
    // 这些标志必须在读取后统一清除，否则会残留至下一次复位
    if (RCC_GetFlagStatus(RCC_FLAG_IWDGRST) != RESET) return RESET_REASON_IWDG;
    if (RCC_GetFlagStatus(RCC_FLAG_WWDGRST) != RESET) return RESET_REASON_WWDG;
    if (RCC_GetFlagStatus(RCC_FLAG_SFTRST)  != RESET) return RESET_REASON_SOFTWARE;
    if (RCC_GetFlagStatus(RCC_FLAG_PORRST)  != RESET) return RESET_REASON_POR;
    if (RCC_GetFlagStatus(RCC_FLAG_LPWRRST) != RESET) return RESET_REASON_LOWPOWER;
    return RESET_REASON_UNKNOWN;
}

// ---------------- 初始化 ----------------
// 必须在 main() 早期调用：越早调用越好，以确保看门狗复位标志
// 不被其它初始化代码清除。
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

// 主循环停滞记录。不写入 (pc,lr,cfsr) 现场字段：
//   1) 停滞属性能事件，占用 PC 字段会污染真正的异常现场分析；
//   2) 不能覆盖已记录的严重故障，否则 HardFault/IWDG 等真实原因被冲成
//      LOOP_STALL，而 LOOP_STALL 不在 fault_is_blocking() 中，会导致
//      下次上电不再锁存故障。
// 时长与次数由独立计数暴露（FaultLog_GetLoopStall*）。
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
    // 时钟源为 IRC32K：GD32F4 典型 40kHz（ST F4 的 LSI 是 32kHz，沿用会让超时短 20%）。
    // 40kHz/64 = 625Hz（每格 1.6ms），reload = 625 * IWDG_TIMEOUT_MS / 1000。
    // 必须先乘后除；写成 (40000/64/1000)*MS 会被整数截断为 0，RLR=0 时超时约 2ms。
    IWDG_SetPrescaler(IWDG_Prescaler_64);
    IWDG_SetReload((uint16_t)((40000u / 64u) * IWDG_TIMEOUT_MS / 1000u));   // = 625 -> 标称 1s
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

// ---------------- 关键任务心跳（R8/FW-2） ----------------
// 任务循环末尾递增自己的心跳计数；Watchdog_LoopPass 检查全部都在推进
// 才喂狗，任一任务卡死 -> 停喂 -> IWDG 复位。
#define WATCHDOG_TASK_MAX          4u
#define WATCHDOG_HB_STALL_PASSES   300u   /* 10ms/次 => 3s 不动判卡死 */

static volatile uint32_t *s_hb_ptr[WATCHDOG_TASK_MAX];
static uint32_t s_hb_last[WATCHDOG_TASK_MAX];
static uint16_t s_hb_miss[WATCHDOG_TASK_MAX];
static uint8_t  s_hb_count = 0u;

void Watchdog_RegisterHeartbeat(volatile uint32_t *counter) {
    if (counter == 0 || s_hb_count >= WATCHDOG_TASK_MAX) {
        return;
    }
    s_hb_ptr[s_hb_count]  = counter;
    s_hb_last[s_hb_count] = *counter;
    s_hb_miss[s_hb_count] = 0u;
    s_hb_count++;
}

void Watchdog_Refresh(void) {
    if (s_wdg_enabled) {
        IWDG_ReloadCounter();
    }
}

// 主循环健康检查 + 喂狗。仅当控制节拍仍在推进时才喂狗：
//   主循环卡死 -> 本函数不被调用 -> IWDG 复位
//   TIM6 中断已死 -> 节拍不推进 -> 停止喂狗 -> IWDG 复位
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

    // R8/FW-2：任一已登记的关键任务心跳停摆 -> 停喂狗（IWDG 复位）
    {
        uint8_t i;
        for (i = 0u; i < s_hb_count; i++) {
            if (*s_hb_ptr[i] != s_hb_last[i]) {
                s_hb_last[i] = *s_hb_ptr[i];
                s_hb_miss[i] = 0u;
            } else if (++s_hb_miss[i] > (uint16_t)WATCHDOG_HB_STALL_PASSES) {
                FaultLog_NoteLoopStall(0u);
                return;                   // 故意不喂狗
            }
        }
    }

#if WATCHDOG_REBOOT_ON_LATCHED_FAULT
    if (FaultLog_GetLastFault() != FAULT_NONE) {
        return;                             // 故障未清除则不喂狗
    }
#endif

    Watchdog_Refresh();
}
