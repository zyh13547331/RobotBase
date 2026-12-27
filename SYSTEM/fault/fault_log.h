#ifndef __FAULT_LOG_H
#define __FAULT_LOG_H

#include "stm32f4xx.h"
#include <stdint.h>

// ============================================================
//  故障记录 / 复位原因 / 独立看门狗
//
//  存储介质：RTC 后备寄存器 (BKP_DR0..7)，VDD/VBAT 保持，
//            普通复位、看门狗复位都不会丢失；只有后备域复位或断电才清。
//  用途：HardFault 等异常现场可在复位后用调试口/上行帧读出来。
// ============================================================

typedef enum {
    FAULT_NONE = 0,
    FAULT_NMI,
    FAULT_HARDFAULT,
    FAULT_MEMMANAGE,
    FAULT_BUSFAULT,
    FAULT_USAGEFAULT,
    FAULT_STACK,
    FAULT_ASSERT,
    FAULT_IWDG_RESET,       // 上电时发现上次是看门狗复位
    FAULT_LOOP_STALL,       // 主循环单次迭代超时
    FAULT_SENSOR_LOST,      // 安全相关传感器全体失效
    FAULT_CODE_MAX
} FaultCode_t;

typedef enum {
    RESET_REASON_UNKNOWN = 0,
    RESET_REASON_POR,       // 上电复位
    RESET_REASON_SOFTWARE,  // 软件复位
    RESET_REASON_IWDG,      // 独立看门狗
    RESET_REASON_WWDG,      // 窗口看门狗
    RESET_REASON_LOWPOWER   // 低功耗
} ResetReason_t;

// ---- 看门狗配置 ----
// 时钟源 IRC32K 典型 40kHz（GD32F4），故实际超时时间有约 ±40% 误差：
//   PSC=64 -> 标称 625Hz，reload=625 -> 标称 1s（最坏约 0.6s ~ 1.7s）
#define IWDG_ENABLE             1
#define IWDG_TIMEOUT_MS         1000u
// 主循环单次迭代超过该值即记录 LOOP_STALL（不直接复位，便于观察）
#define WATCHDOG_MAX_LOOP_MS    300u
// 1 = 锁存故障且一直未清除时停止喂狗强制复位（注意可能形成复位循环）
#define WATCHDOG_REBOOT_ON_LATCHED_FAULT   0

void          FaultLog_Init(void);          // 必须在 main 早期调用
void          FaultLog_Record(FaultCode_t code, uint32_t pc, uint32_t lr, uint32_t cfsr);
FaultCode_t   FaultLog_GetLastFault(void);
uint32_t      FaultLog_GetLastPC(void);
uint32_t      FaultLog_GetLastLR(void);
uint32_t      FaultLog_GetLastCFSR(void);
uint32_t      FaultLog_GetFaultCount(void);
uint32_t      FaultLog_GetBootCount(void);
ResetReason_t FaultLog_GetResetReason(void);
void          FaultLog_ClearFault(void);
const char*   FaultLog_CodeToString(FaultCode_t code);
const char*   FaultLog_ResetReasonToString(ResetReason_t r);

// ---- 主循环停滞诊断 ----
// 与 FaultLog_Record 分离：不用 (pc,lr,cfsr) 现场字段承载时长，
// 也不会覆盖已记录的严重故障（详见 fault_log.c 注释）。
void     FaultLog_NoteLoopStall(uint32_t elapsed_ms);
uint32_t FaultLog_GetLoopStallCount(void);
uint32_t FaultLog_GetLoopStallMaxMs(void);

// ---- 看门狗 ----
void    Watchdog_Init(void);
// R8/FW-2：关键任务心跳登记。所有已登记心跳均在推进时才喂狗
void    Watchdog_RegisterHeartbeat(volatile uint32_t *counter);
void    Watchdog_Refresh(void);
uint8_t Watchdog_IsEnabled(void);
// 主循环每完成一次迭代调用：内部累计迭代耗时，超时则记录 FAULT_LOOP_STALL
void    Watchdog_LoopPass(void);

#endif
