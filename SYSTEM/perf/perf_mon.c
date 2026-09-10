#include "perf_mon.h"

// ============================================================
//  DWT 周期计数 + 栈水位实现
// ============================================================

typedef struct {
    uint32_t last;
    uint32_t max;
    uint32_t budget_us;
    uint32_t overrun;
} Perf_Isr_t;

static Perf_Isr_t s_isr[PERF_ID_COUNT];

static uint8_t s_available = 0;

// ---------------- DWT ----------------
void Perf_Init(void) {
    uint8_t i;

    for (i = 0; i < PERF_ID_COUNT; i++) {
        s_isr[i].last       = 0;
        s_isr[i].max        = 0;
        s_isr[i].budget_us  = 0;      // 0 = 不检查预算
        s_isr[i].overrun    = 0;
    }

    // 使能跟踪与 DWT 周期计数器
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    // 回读确认（部分调试器/低功耗模式会禁掉）
    s_available = ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0u) ? 1u : 0u;
}

uint8_t Perf_IsAvailable(void) {
    return s_available;
}

// ---------------- ISR 计时 ----------------
uint32_t Perf_IsrEnter(void) {
    if (!s_available) return 0u;
    return DWT->CYCCNT;
}

void Perf_IsrExit(uint8_t id, uint32_t t0) {
    uint32_t d;
    if (!s_available || id >= PERF_ID_COUNT || t0 == 0u) return;

    d = DWT->CYCCNT - t0;
    s_isr[id].last = d;
    if (d > s_isr[id].max) s_isr[id].max = d;

    if (s_isr[id].budget_us != 0u && Perf_CyclesToUs(d) > s_isr[id].budget_us) {
        s_isr[id].overrun++;
    }
}

uint32_t Perf_GetIsrLastCycles(uint8_t id) {
    return (id < PERF_ID_COUNT) ? s_isr[id].last : 0u;
}

uint32_t Perf_GetIsrMaxCycles(uint8_t id) {
    return (id < PERF_ID_COUNT) ? s_isr[id].max : 0u;
}

uint32_t Perf_GetIsrOverrunCount(uint8_t id) {
    return (id < PERF_ID_COUNT) ? s_isr[id].overrun : 0u;
}

void Perf_IsrStatsReset(void) {
    uint8_t i;
    for (i = 0; i < PERF_ID_COUNT; i++) {
        s_isr[i].max     = 0;
        s_isr[i].overrun = 0;
    }
}

void Perf_SetIsrBudgetUs(uint8_t id, uint32_t budget_us) {
    if (id < PERF_ID_COUNT) s_isr[id].budget_us = budget_us;
}

// 周期数 -> 时间。这里刻意先除后乘，避免 32 位溢出。
// 时间(us) = cycles / (HCLK_MHz)
uint32_t Perf_CyclesToUs(uint32_t cycles) {
    uint32_t mhz = SystemCoreClock / 1000000u;
    if (mhz == 0u) return 0u;
    return cycles / mhz;
}

uint32_t Perf_CyclesToNs(uint32_t cycles) {
    uint32_t mhz = SystemCoreClock / 1000000u;
    if (mhz == 0u) return 0u;
    return (cycles * 1000u) / mhz;
}

// ---------------- 栈水位 ----------------
// 栈顶/栈底由启动文件导出的符号给出，取真实边界而不是 C 侧宏
extern uint32_t __initial_sp;    // 栈顶（高地址）
extern uint32_t __StackBottom;   // 栈底（低地址）

static uint32_t s_stack_top    = 0;
static uint32_t s_stack_bottom = 0;
static uint32_t s_fill_top     = 0;
static uint8_t  s_stack_filled = 0;

// 只填充 [bottom, top - PERF_STACK_RESERVE_BYTES)，扫描也止于该边界，
// 因此既不会踩到活动调用帧，也不会扫进 .bss。
void Perf_StackFill(void) {
    volatile uint32_t *p;
    uint32_t words;
    uint32_t i;

    s_stack_top    = (uint32_t)(&__initial_sp);
    s_stack_bottom = (uint32_t)(&__StackBottom);

    if (s_stack_top <= s_stack_bottom) return;
    if ((s_stack_top - s_stack_bottom) <= (PERF_STACK_RESERVE_BYTES + 64u)) return;

    s_fill_top = s_stack_top - PERF_STACK_RESERVE_BYTES;
    words = (s_fill_top - s_stack_bottom) / 4u;

    p = (volatile uint32_t *)s_stack_bottom;
    for (i = 0; i < words; i++) {
        p[i] = PERF_STACK_PATTERN;
    }
    s_stack_filled = 1;
}

uint32_t Perf_StackSizeBytes(void) {
    if (s_stack_top <= s_stack_bottom) return 0u;
    return s_stack_top - s_stack_bottom;
}

uint32_t Perf_StackUsedBytes(void) {
    volatile uint32_t *p;
    uint32_t words;
    uint32_t i;

    if (!s_stack_filled) return 0u;

    words = (s_fill_top - s_stack_bottom) / 4u;
    p = (volatile uint32_t *)s_stack_bottom;
    for (i = 0; i < words; i++) {
        if (p[i] != PERF_STACK_PATTERN) {
            // 第一个被破坏的字 => 栈曾深到此处
            return s_stack_top - (s_stack_bottom + i * 4u);
        }
    }
    // 填充区完好 => 最大用量还没进到填充区，返回保留区大小作为上界
    return s_stack_top - s_fill_top;
}

uint32_t Perf_StackFreeBytes(void) {
    uint32_t used = Perf_StackUsedBytes();
    uint32_t size = Perf_StackSizeBytes();
    return (used >= size) ? 0u : (size - used);
}

uint8_t Perf_StackIsAtRisk(void) {
    volatile uint32_t *p;
    uint32_t words;
    uint32_t i;

    if (!s_stack_filled) return 0u;

    words = (s_fill_top - s_stack_bottom) / 4u;
    if (words < 16u) return 1u;

    // 填充区最低 64 字节被改写 => 栈已非常接近极限
    p = (volatile uint32_t *)s_stack_bottom;
    for (i = 0; i < 16u; i++) {
        if (p[i] != PERF_STACK_PATTERN) return 1u;
    }
    return 0u;
}
