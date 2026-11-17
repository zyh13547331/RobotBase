#ifndef __FUNCTION_H
#define __FUNCTION_H

#include "stm32f4xx.h"
#include "timer_config.h"
#include "motor_drive.h"
#include "motor_control.h"
#include "pid_controller.h"
#include "ultrasonic.h"   // 超声波 HC-SR04 模块（TIM4 捕获）
#include "bno085.h"       // BNO085 姿态传感器模块
#include "delay.h"
#include "gps.h"
#include "comm.h"          // RDK X5 二进制通信（USART2）
#include "power_mon.h"     // 电池电压(PA4/ADC1_IN4) + GPS 电源(PA15)
#include "chassis.h"       // 底盘安全监督器
#include "fault_log.h"     // 故障记录 / 复位原因 / IWDG
#include "perf_mon.h"      // ISR 耗时 / 栈水位

// ========== 对外暴露的变量 ==========
extern Motor_HandleTypeDef motor_left, motor_right;
extern PID_HandleTypeDef pid_left, pid_right;
extern WheelCtrl_t wheel_left, wheel_right;
// time_ms 已在 timer_config.h 中声明（系统节拍，TIM6 中断递增）

// 串口错误计数（定义在 stm32f4xx_it.c）
extern volatile uint32_t g_uart1_err, g_uart5_err, g_uart6_err;

// ========== 核心函数 ==========
void Init(void);              // 所有硬件初始化（顺序不可随意调整）
void Funcation(void);         // 系统运行主循环
void Motor_Control_Update(void); // 100Hz 控制拍（TIM6 中断调用）
void Debug_PrintStatus(void);    // 状态快照（非阻塞 printf）
void Debug_PrintPerf(void);      // 控制周期/ISR 耗时/栈水位

#endif
