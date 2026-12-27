#include "power_mon.h"

// ============================================================
//  电池电压 + GPS 电源
// ============================================================

// 裁剪版 StdPeriph 的 ADC 头里没有校准位，直接用寄存器位定义
// （F4 ADC_CR2: bit2 = CAL, bit3 = RSTCAL）
#define ADC_CR2_CAL_BIT     ((uint32_t)0x00000004)
#define ADC_CR2_RSTCAL_BIT  ((uint32_t)0x00000008)

#define BATT_ADC_MAX        4095.0f

static volatile uint16_t s_batt_mv = 0;
static volatile uint8_t  s_batt_stale = 0;   /* FW-5：采样连续失败 -> 过期 */
static uint32_t          s_batt_fail_cnt = 0;          // 滤波后的电池电压(mV)
static volatile uint8_t  s_batt_pct = BATT_PCT_UNKNOWN;
static volatile uint16_t s_batt_raw = 0;         // 最近一拍去极值后的平均 ADC 码（诊断用）
static uint8_t  s_gps_on = 0;
static uint32_t s_last_sample_tick = 0;

// ---------------- 单次 ADC 采样（带超时）----------------
static int16_t Batt_AdcSample(void)
{
    uint32_t guard = 200000u;                    // 约 24us/次，超时即判定异常

    ADC_SoftwareStartConv(BATT_ADC);
    while (ADC_GetFlagStatus(BATT_ADC, ADC_FLAG_EOC) == RESET) {
        if (--guard == 0u) return -1;
    }
    return (int16_t)ADC_GetConversionValue(BATT_ADC);   // 读 DR 会清 EOC
}

// ---------------- mV -> 百分比 ----------------
static uint8_t Batt_MvToPercent(uint16_t mv)
{
    uint32_t span;

    if (mv == 0u) return BATT_PCT_UNKNOWN;
    if (mv <= BATT_EMPTY_MV) return 0u;
    if (mv >= BATT_FULL_MV)  return 100u;

    span = (uint32_t)(BATT_FULL_MV - BATT_EMPTY_MV);
    return (uint8_t)(((uint32_t)(mv - BATT_EMPTY_MV) * 100u) / span);
}

// ---------------- GPS 电源脚 ----------------
void Power_GpsPower(uint8_t on)
{
    uint8_t level = on ? 1u : 0u;

#if (GPS_PWR_ACTIVE_HIGH == 0)
    level = (uint8_t)(!level);
#endif

    if (level) GPIO_SetBits(GPS_PWR_PORT, GPS_PWR_PIN);
    else       GPIO_ResetBits(GPS_PWR_PORT, GPS_PWR_PIN);

    s_gps_on = on ? 1u : 0u;
}

uint8_t Power_GpsIsOn(void)
{
    return s_gps_on;
}

// ============================================================
//  初始化
//  顺序要求：必须在 Timer_FreeJtagPins() 之后调用，
//            否则 PA15 仍是 JTDI，GPIO 配置不生效。
// ============================================================
void Power_Init(void)
{
    GPIO_InitTypeDef        gpio;
    ADC_CommonInitTypeDef   adc_common;
    ADC_InitTypeDef         adc;
    uint32_t                guard;

    // ---- 1) PA4 模拟输入 ----
    RCC_AHB1PeriphClockCmd(BATT_GPIO_CLK, ENABLE);
    gpio.GPIO_Pin   = BATT_GPIO_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AN;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    GPIO_Init(BATT_GPIO_PORT, &gpio);

    // ---- 2) ADC1：PCLK2(84MHz)/4 = 21MHz（F4 上限 36MHz）----
    RCC_APB2PeriphClockCmd(BATT_ADC_CLK, ENABLE);

    ADC_CommonStructInit(&adc_common);
    adc_common.ADC_Mode             = ADC_Mode_Independent;
    adc_common.ADC_Prescaler        = ADC_Prescaler_Div4;
    adc_common.ADC_DMAAccessMode    = ADC_DMAAccessMode_Disabled;
    adc_common.ADC_TwoSamplingDelay = ADC_TwoSamplingDelay_5Cycles;
    ADC_CommonInit(&adc_common);

    ADC_StructInit(&adc);
    adc.ADC_Resolution          = ADC_Resolution_12b;
    adc.ADC_ScanConvMode        = DISABLE;
    adc.ADC_ContinuousConvMode  = DISABLE;
    adc.ADC_ExternalTrigConv    = ADC_ExternalTrigConv_T1_CC1;
    adc.ADC_ExternalTrigConvEdge= ADC_ExternalTrigConvEdge_None;   // 纯软件触发
    adc.ADC_DataAlign           = ADC_DataAlign_Right;
    adc.ADC_NbrOfConversion     = 1;
    ADC_Init(BATT_ADC, &adc);

    // 长采样时间：分压电阻通常几十 k，源阻抗高，480 周期更稳
    ADC_RegularChannelConfig(BATT_ADC, BATT_ADC_CHANNEL, 1, ADC_SampleTime_480Cycles);

    ADC_Cmd(BATT_ADC, ENABLE);

    // ---- 3) 校准（库已裁剪，直接写 CR2）----
    BATT_ADC->CR2 |= ADC_CR2_RSTCAL_BIT;
    guard = 100000u;
    while (((BATT_ADC->CR2 & ADC_CR2_RSTCAL_BIT) != 0u) && (--guard != 0u)) { }
    BATT_ADC->CR2 |= ADC_CR2_CAL_BIT;
    guard = 100000u;
    while (((BATT_ADC->CR2 & ADC_CR2_CAL_BIT) != 0u) && (--guard != 0u)) { }

    // ---- 4) PA15 = GPS 电源使能 ----
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    gpio.GPIO_Pin   = GPS_PWR_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_OUT;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    GPIO_Init(GPS_PWR_PORT, &gpio);
    Power_GpsPower(1);          // 默认上电就给 GPS 供电（GPS_Init 在其后）
}

// ============================================================
//  主循环采样（100ms 一次，去极值平均 + 一阶低通）
// ============================================================
void Power_Update(void)
{
    uint32_t sum = 0;
    uint32_t sum_x;                 // 去极值后的和（去掉一次最大、一次最小）
    uint16_t n = 0;
    uint16_t i;
    uint16_t mv;
    int16_t  raw;
    uint16_t raw_min = 0xFFFFu;
    uint16_t raw_max = 0u;

    if ((uint32_t)(time_ms - s_last_sample_tick) < POWER_SAMPLE_PERIOD_TICKS) return;
    s_last_sample_tick = time_ms;

    // ---- 1) 多点采样：记录和/最大/最小 ----
    for (i = 0; i < POWER_ADC_AVG_N; i++) {
        raw = Batt_AdcSample();
        if (raw < 0) {
            // FW-5：单次超时本拍作废；连续失败则置"过期"标志，
            // 避免上层把陈旧的旧电压当"正常电压"使用
            if (s_batt_fail_cnt < 1000u) {
                s_batt_fail_cnt++;
            }
            if (s_batt_fail_cnt >= 3u) {
                s_batt_stale = 1u;
            }
            return;
        }
        sum += (uint32_t)raw;
        if ((uint16_t)raw < raw_min) raw_min = (uint16_t)raw;
        if ((uint16_t)raw > raw_max) raw_max = (uint16_t)raw;
        n++;
    }

    // ---- 2) 去掉最大最小各一个再平均 ----
    // 电机 PWM / 开关电源会在分压网络上耦出偶发尖峰，直接平均会把尖峰
    // 按 1/N 的权重带进结果（表现为电压区间跳动）；去极值后尖峰基本被吃掉。
    sum_x = sum;
    if (n > 2u) {
        sum_x -= (uint32_t)raw_min + (uint32_t)raw_max;
        n -= 2u;
    }

    // mv = adc * Vref * 分压比 / 满量程
    mv = (uint16_t)((float)sum_x / (float)n * BATT_VREF_MV * BATT_VDIV_RATIO / BATT_ADC_MAX + 0.5f);

    // 记录原始码（去极值平均），供标定时反推 VREF / 分压比
    s_batt_raw = (uint16_t)((sum_x + (uint32_t)(n / 2u)) / (uint32_t)n);

    // ---- 3) 一阶低通：alpha = 1/8，100ms 一拍 => 时间常数约 0.8s ----
    // 比原来的 1/4 更平滑；电池电压是秒级物理量，慢一点没有副作用。
    if (s_batt_mv == 0u) {
        s_batt_mv = mv;
    } else {
        s_batt_mv = (uint16_t)(((uint32_t)s_batt_mv * 7u + mv) / 8u);
    }

    // ---- 4) 百分比 ----
    // mv 已经过低通（时间常数约 0.8s），1% 对应 21mV，边界不会频繁来回跳，
    // 这里不再额外做迟滞，免得掩盖真实的电池跌落。
    s_batt_pct = Batt_MvToPercent(s_batt_mv);
    s_batt_fail_cnt = 0u;          // FW-5：采样恢复 -> 清过期
    s_batt_stale = 0u;
}

uint8_t Power_IsBattStale(void)
{
    return s_batt_stale;
}

uint16_t Power_GetBattMv(void)
{
    // 量化到 10mV 再上报：低通后的残差只有几 mV，不量化的话上位机日志里
    // 会一直看到末位跳动（11.70/11.69/11.71 来回），读数看着像不稳。
    // 只在读出时量化，不回写 s_batt_mv，避免量化误差进到下一拍低通里累积。
    return (uint16_t)((s_batt_mv / 10u) * 10u);
}

uint8_t Power_GetBattPercent(void)
{
    return s_batt_pct;
}

// 最近一拍去极值平均后的 ADC 原始码（0~4095），用于验证参考电压/分压比
uint16_t Power_GetBattRaw(void)
{
    return s_batt_raw;
}

// 反推：把实测电压代进去，得到"固件视角"的等效 VREF。
// 若此处算出的值明显偏离 3300，说明板上的 VREF+ 不是 3.3V。
uint16_t Power_GetBattVrefImplied(uint16_t measured_batt_mv)
{
    float volts_at_pin;

    if (s_batt_raw == 0u || measured_batt_mv == 0u) return 0u;

    volts_at_pin = (float)measured_batt_mv / BATT_VDIV_RATIO / 1000.0f;   // V
    return (uint16_t)(volts_at_pin * BATT_ADC_MAX / (float)s_batt_raw * 1000.0f + 0.5f);   // mV
}

uint8_t Power_IsBattLow(void)
{
#if (BATT_LOW_MV == 0u)
    return 0u;
#else
    return (s_batt_mv != 0u && s_batt_mv < (uint16_t)BATT_LOW_MV) ? 1u : 0u;
#endif
}
