#ifndef __POWER_MON_H
#define __POWER_MON_H

#include "stm32f4xx.h"
#include "timer_config.h"   // CTRL_TICK_MS

// ============================================================
//  电源监控 + GPS 电源控制
//   电池电压：PA4 (ADC1_IN4)，外部分压后进 ADC
//   GPS 电源：PA15 (GPSON_OFF)，普通推挽输出
//   ⚠ PA15 复位后是 JTDI，必须等 Timer_FreeJtagPins() 关掉 JTAG-DP 之后
//     再配置为 GPIO，否则写 PA15 无效（本模块 Power_Init 里有说明）
// ============================================================

// ===== 电池采样通道 =====
#define BATT_ADC            ADC1
#define BATT_ADC_CHANNEL    ADC_Channel_4          // PA4 = IN4
#define BATT_GPIO_PORT      GPIOA
#define BATT_GPIO_PIN       GPIO_Pin_4
#define BATT_GPIO_CLK       RCC_AHB1Periph_GPIOA
#define BATT_ADC_CLK        RCC_APB2Periph_ADC1

// 分压比 = (R上 + R下) / R下，即 PA4 处电压 = VBAT / BATT_VDIV_RATIO
// 标定要求：必须使用稳压源，不能用电池 + 万用表现场估读。
//   原因：电池端电压随负载漂移约 ±0.15V，两仪表非同步读取会把该误差计入比值。
// 标定公式：新比值 = 旧比值 × 实测电压 ÷ 遥测值
// 2026-11-26 实测标定：
//   电池端 11.5V、PA4 对地 1.2V，实际分压比 = 11.5 / 1.2 = 9.58。
//   原取值 11.0 会导致约 +15% 的系统性偏高。
//   同时反推 VREF = 1.2 × 4095 / 1489 ≈ 3.30V，说明参考电压正常，
//   偏差全部来自分压比，不应通过修改 BATT_VREF_MV 来补偿。
#define BATT_VDIV_RATIO     9.58f
// ADC 参考电压（mV）。VREF+ 接 3.3V 时为 3300
#define BATT_VREF_MV        3300.0f
// 采样节流与平均次数（每次转换约 24us）
// 16 次采样 ≈ 0.4ms，对 100ms 周期没有压力；样本多了去极值平均才站得住
#define POWER_SAMPLE_PERIOD_TICKS   (100u / CTRL_TICK_MS)   // 100ms
#define POWER_ADC_AVG_N             16u

// 电量估算区间（线性映射，仅作提示；按实际电池改）
#define BATT_EMPTY_MV       10500u      // 0%
#define BATT_FULL_MV        12600u      // 100%
// 低压告警阈值（0 = 关闭告警）
#define BATT_LOW_MV         10800u
// 百分比未知
#define BATT_PCT_UNKNOWN    0xFFu

// ===== GPS 电源使能 =====
#define GPS_PWR_PORT        GPIOA
#define GPS_PWR_PIN         GPIO_Pin_15            // GPSON_OFF
#define GPS_PWR_ACTIVE_HIGH 1                      // 1=高电平给 GPS 供电；若模块相反改 0

// ===== 接口 =====
void     Power_Init(void);                 // 须在 Timer_FreeJtagPins() 之后调用
void     Power_Update(void);               // 主循环调用，内部 100ms 节流
uint8_t  Power_IsBattStale(void);          // FW-5：连续 3 拍采样失败 = 1
uint16_t Power_GetBattMv(void);            // 电池电压 mV，0 = 采样失败/未就绪
uint8_t  Power_GetBattPercent(void);       // 0~100，BATT_PCT_UNKNOWN = 未知
uint8_t  Power_IsBattLow(void);            // 1 = 低于 BATT_LOW_MV
uint16_t Power_GetBattRaw(void);           // 最近一拍去极值后的平均 ADC 码（诊断/标定）
uint16_t Power_GetBattVrefImplied(uint16_t measured_batt_mv); // 用实测电压反推等效 VREF(mV)

void     Power_GpsPower(uint8_t on);       // 1=供电 0=断电
uint8_t  Power_GpsIsOn(void);

#endif
