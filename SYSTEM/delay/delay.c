#include "delay.h"
#include "sys.h"

// ============================================================
//  延时实现（兼容 FreeRTOS，具备自锁保护）
//
//  重要约束：
//  SysTick 归 FreeRTOS 用于产生调度节拍。本模块严禁访问
//  SysTick->LOAD / VAL / CTRL，否则 RTOS 节拍停止，
//  所有 vTaskDelay() 将永久阻塞。
//
//  时间基准自动选择（按优先级）：
//    0 = DWT->CYCCNT（周期计数器，fac_us 个周期/微秒）
//    1 = TIM4->CNT  （超声波定时器，1 tick = 1us，实测稳定可用）
//    2 = 软件循环   （最终兜底，精度较低）
//
//  所有等待循环均设硬性上限：即使计数器停止运行（如调试器暂停、
//  芯片勘误），循环也会退出，不会让任务永久挂起。
// ============================================================

#define DELAY_TB_DWT     0u
#define DELAY_TB_TIM4    1u
#define DELAY_TB_LOOP    2u

static u32 fac_us   = 0;    // 每微秒对应的周期数
static u8  s_dwt_ok = 0;    // 1 = 已确认 DWT->CYCCNT 在递增
static u8  s_tb     = DELAY_TB_LOOP;

// 使能 DWT 周期计数器，并验证其确实在递增。
static void Delay_DwtInit(void)
{
    u32 a, b;
    volatile u32 i;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    // 自检：短暂空转后计数值必须变化，否则判定该计数器不可用。
    a = DWT->CYCCNT;
    for (i = 0; i < 64u; i++) { }
    b = DWT->CYCCNT;

    s_dwt_ok = ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0u && b != a) ? 1u : 0u;
}

// 选择当前可用的最优时间基准。
// 采用惰性重选的因：TIM4 只有在 Ultrasonic_Init() 执行后才开始计数。
static void Delay_PickTimeBase(void)
{
    if (s_dwt_ok) {
        s_tb = DELAY_TB_DWT;
    } else if ((TIM4->CR1 & TIM_CR1_CEN) != 0u) {
        s_tb = DELAY_TB_TIM4;      // 84MHz/84 = 1MHz，即 1 tick = 1us
    } else {
        s_tb = DELAY_TB_LOOP;
    }
}

void delay_init(u8 SYSCLK)
{
    // SYSCLK 单位为 MHz，例如 168 表示每微秒 168 个周期
    fac_us = (u32)SYSCLK;

    // 不在此配置 SysTick：其所有权属于 FreeRTOS。
    Delay_DwtInit();
    Delay_PickTimeBase();
}

// 当前实际使用的时间基准（供启动诊断使用）。
uint8_t delay_timebase(void)
{
    return s_tb;
}

// 以忙等方式延时 nus 微秒（不超过 10000us，更长延时由调用者分段）。
// 执行期间保持中断使能，以确保 RTOS 节拍持续运行。
static void delay_us_inner(u32 nus)
{
    u32 start;
    u32 ticks;
    u32 guard;
    volatile u32 n;

    if (nus == 0u) return;

    Delay_PickTimeBase();          // TIM4 可能刚刚被使能

    switch (s_tb) {
    case DELAY_TB_DWT:
        ticks = nus * fac_us;
        start = DWT->CYCCNT;
        // 计数器正常运行时，循环次数不会超过 ticks。
        // 附加余量仅用于覆盖等待途中计数停止的情况（调试器暂停、芯片勘误），
        // 此时主动退出，避免任务永久挂起。
        guard = ticks + 1000u;
        while ((DWT->CYCCNT - start) < ticks) {
            if (--guard == 0u) break;
        }
        break;

    case DELAY_TB_TIM4:
        // TIM4 计数频率为 1MHz，1 tick 恰好等于 1us。
        // 该计数器为 16 位，使用 16 位无符号减法可正确处理回绕。
        start = TIM4->CNT;
        guard = nus + 1000u;
        while ((u16)((u16)TIM4->CNT - (u16)start) < (u16)nus) {
            if (--guard == 0u) break;
        }
        break;

    default:
        // 最终兜底：每轮约 4 个周期，同样受硬性上限约束。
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
        delay_init(168);          // 尚未初始化时采用默认主频
    }

    // 单次等待分段执行，防止意外停摆导致调用者长时间阻塞。
    while (nus > 10000u) {
        delay_us_inner(10000u);
        nus -= 10000u;
    }
    delay_us_inner(nus);
}

void delay_ms(u16 nms)
{
    // 采用忙等实现，不依赖 RTOS，可在调度器启动前使用。
    // 任务代码应优先使用 vTaskDelay(pdMS_TO_TICKS(n))。
    while (nms > 0u) {
        u16 chunk = (nms > 10u) ? 10u : nms;
        delay_us((u32)chunk * 1000u);
        nms = (u16)(nms - chunk);
    }
}
