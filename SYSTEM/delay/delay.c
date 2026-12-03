#include "delay.h"
#include "sys.h"

// ============================================================
//  Delay implementation (FreeRTOS compatible, fail-safe)
//
//  IMPORTANT:
//  SysTick is OWNED BY FreeRTOS (scheduler tick). This module must
//  NEVER touch SysTick->LOAD / VAL / CTRL, otherwise the RTOS tick
//  stops and every vTaskDelay() blocks forever.
//
//  Time base selection (auto-detected, in priority order):
//    0 = DWT->CYCCNT (cycle counter, fac_us cycles/us)
//    1 = TIM4->CNT   (ultrasonic timer, 1 tick = 1us)  <- proven reliable
//    2 = crude loop  (last resort, approximate)
//
//  Every wait is hard-capped so a stalled counter can never wedge a
//  task forever (this previously caused a total firmware hang).
// ============================================================

#define DELAY_TB_DWT     0u
#define DELAY_TB_TIM4    1u
#define DELAY_TB_LOOP    2u

static u32 fac_us   = 0;    // cycles per microsecond
static u8  s_dwt_ok = 0;    // 1 = DWT->CYCCNT confirmed running
static u8  s_tb     = DELAY_TB_LOOP;

// Enable DWT cycle counter and verify that it actually counts.
static void Delay_DwtInit(void)
{
    u32 a, b;
    volatile u32 i;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    // Verify: the counter must change after a short spin.
    a = DWT->CYCCNT;
    for (i = 0; i < 64u; i++) { }
    b = DWT->CYCCNT;

    s_dwt_ok = ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0u && b != a) ? 1u : 0u;
}

// Pick the best available time base. Re-checked lazily because TIM4 only
// starts running after Ultrasonic_Init().
static void Delay_PickTimeBase(void)
{
    if (s_dwt_ok) {
        s_tb = DELAY_TB_DWT;
    } else if ((TIM4->CR1 & TIM_CR1_CEN) != 0u) {
        s_tb = DELAY_TB_TIM4;      // 84MHz/84 = 1MHz -> exactly 1us per tick
    } else {
        s_tb = DELAY_TB_LOOP;
    }
}

void delay_init(u8 SYSCLK)
{
    // SYSCLK in MHz, e.g. 168 -> 168 cycles per us
    fac_us = (u32)SYSCLK;

    // Do NOT configure SysTick: FreeRTOS owns it.
    Delay_DwtInit();
    Delay_PickTimeBase();
}

// Which time base is actually in use (for boot diagnostics).
uint8_t delay_timebase(void)
{
    return s_tb;
}

// Busy-wait for nus microseconds (<= 10000us, caller splits longer waits).
// Interrupts stay enabled so the RTOS tick keeps running.
static void delay_us_inner(u32 nus)
{
    u32 start;
    u32 ticks;
    u32 guard;
    volatile u32 n;

    if (nus == 0u) return;

    Delay_PickTimeBase();          // TIM4 may have just been enabled

    switch (s_tb) {
    case DELAY_TB_DWT:
        ticks = nus * fac_us;
        start = DWT->CYCCNT;
        // A running counter cannot need more than `ticks` passes. The margin
        // only matters if the counter stalls mid-wait (debugger halt, errata);
        // then we bail out instead of hanging the task forever.
        guard = ticks + 1000u;
        while ((DWT->CYCCNT - start) < ticks) {
            if (--guard == 0u) break;
        }
        break;

    case DELAY_TB_TIM4:
        // TIM4 runs at 1MHz: 1 tick == 1us exactly. 16-bit counter, so
        // 16-bit unsigned subtraction handles wrap-around correctly.
        start = TIM4->CNT;
        guard = nus + 1000u;
        while ((u16)((u16)TIM4->CNT - (u16)start) < (u16)nus) {
            if (--guard == 0u) break;
        }
        break;

    default:
        // Last resort: roughly 4 cycles per iteration, hard-capped.
        n = (nus * fac_us) / 4u;
        while (n != 0u) {
            if (--n == 0u) break;
        }
        break;
    }
}

void delay_us(u32 nus)
{
    if (fac_us == 0u) {
        delay_init(168);          // not initialised yet - sane default
    }

    // Bound a single wait so an unexpected stall cannot wedge the caller.
    while (nus > 10000u) {
        delay_us_inner(10000u);
        nus -= 10000u;
    }
    delay_us_inner(nus);
}

void delay_ms(u16 nms)
{
    // Plain busy wait: no RTOS dependency, safe before scheduler start.
    // Task code should prefer vTaskDelay(pdMS_TO_TICKS(n)) instead.
    while (nms > 0u) {
        u16 chunk = (nms > 10u) ? 10u : nms;
        delay_us((u32)chunk * 1000u);
        nms = (u16)(nms - chunk);
    }
}
