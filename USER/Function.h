#ifndef __FUNCTION_H
#define __FUNCTION_H

// 应用层接口。底层外设/全局对象的统一入口是 bsp_system.h
// （包含 stm32f4xx.h 及所有驱动模块、全局对象 extern 声明）。
#include "bsp_system.h"

// ========== 核心函数 ==========
void Init(void);              // 所有硬件初始化（顺序不可随意调整）
void Funcation(void);         // 系统运行主循环（开环测试模式）
void Robot_CommTask(void);     // 通信收发与上报
void Robot_SensorTask(void);   // 超声、IMU、GPS、电源采样
void Robot_DiagnosticTask(void); // 控制台与周期诊断
void Robot_HealthTask(void);   // 看门狗健康检查
void Motor_Control_Update(void); // 100Hz 控制拍（TIM6 中断调用）
void Debug_PrintStatus(void);    // 状态快照（非阻塞 printf）
void Debug_PrintPerf(void);      // 控制周期/ISR 耗时/栈水位

#endif
