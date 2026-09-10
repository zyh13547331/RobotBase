#ifndef __PERF_MON_H
#define __PERF_MON_H

#include "stm32f4xx.h"
#include <stdint.h>

// ============================================================
//  运行时性能监控：DWT 周期计数 + 栈水位
//   - ISR 最坏执行时间实测（替代"靠猜"：中断里套一层 Enter/Exit 即可）
//   - 栈高水位（启动时填充魔数，运行中扫描）
//  全部为非侵入式，DWT 未使能时所有接口退化为空操作。
// ============================================================

// ---- ISR 计时槽位 ----
#define PERF_ID_TIM6        0   // 控制环（最关键，必须远小于 10ms）
#define PERF_ID_TIM4        1   // 超声波捕获
#define PERF_ID_USART2      2   // X5 通信
#define PERF_ID_USART1      3   // 调试口
#define PERF_ID_UART5       4   // BNO085
#define PERF_ID_USART6      5   // GPS
#define PERF_ID_MAINLOOP    6   // 主循环单次迭代
#define PERF_ID_COUNT       7

// ---- 栈水位 ----
// 栈边界由启动文件导出的符号给出（见 CORE/startup_stm32f40_41xxx.s）：
//   __initial_sp  = 栈顶（高地址，栈向下生长）
//   __StackBottom = 栈底（低地址）
// 运行时从符号取真实边界，避免“C 侧宏与启动文件 Stack_Size 不一致”的隐患。
#define PERF_STACK_RESERVE_BYTES  256u   // 填充区顶部保留区（保底当前调用帧）
#define PERF_STACK_PATTERN        0xC0DEF00Du

void     Perf_Init(void);
uint8_t  Perf_IsAvailable(void);

// ISR 计时：在 ISR 入口调用 Perf_IsrEnter()，出口调用 Perf_IsrExit()
uint32_t Perf_IsrEnter(void);
void     Perf_IsrExit(uint8_t id, uint32_t t0);

uint32_t Perf_GetIsrLastCycles(uint8_t id);
uint32_t Perf_GetIsrMaxCycles(uint8_t id);
uint32_t Perf_GetIsrOverrunCount(uint8_t id);   // 超过预算的次数
void     Perf_IsrStatsReset(void);

// 周期数 -> us / ns（按 SystemCoreClock 换算）
uint32_t Perf_CyclesToUs(uint32_t cycles);
uint32_t Perf_CyclesToNs(uint32_t cycles);

// 每路 ISR 的预算(us)，超出即计数，用于发现"ISR 超时"
void     Perf_SetIsrBudgetUs(uint8_t id, uint32_t budget_us);

// ---- 栈水位 ----
// 必须在 main() 最开头、其它初始化之前调用。
// 约束：main() 本身在调用点上用掉的栈必须小于 PERF_STACK_RESERVE_BYTES，
//       否则填充会踩到活动调用帧。
void     Perf_StackFill(void);
uint32_t Perf_StackUsedBytes(void);   // 高水位（自栈顶向下的最大使用量，上界）
uint32_t Perf_StackFreeBytes(void);
uint32_t Perf_StackSizeBytes(void);   // 栈总大小（0 = 未取到边界）
uint8_t  Perf_StackIsAtRisk(void);    // 1 = 已接近/触及填充区边界，必须处理

// 供 ISR 使用的宏（无 DWT 时自动退化为 0 开销）
#define PERF_ISR_ENTER()            Perf_IsrEnter()
#define PERF_ISR_EXIT(id, t0)       Perf_IsrExit((id), (t0))

#endif
