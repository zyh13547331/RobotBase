#ifndef __FUNCTION_H
#define __FUNCTION_H

#include "stm32f4xx.h"
#include "timer_config.h"
#include "motor_drive.h"
#include "pid_controller.h"
#include "ultrasonic.h"   // 超声波 HC-SR04 模块（TIM4 捕获）
#include "bno085.h"       // BNO085 姿态传感器模块
#include "delay.h"
#include "gps.h"
#include "comm.h"          // RDK X5 二进制通信（USART2）

// ========== 对外暴露的变量 ==========
extern Motor_HandleTypeDef motor_left, motor_right;
extern PID_HandleTypeDef pid_left, pid_right;
extern volatile uint32_t time_ms;  // 系统节拍（TIM6 中断每 10ms +1，单调递增）

// ========== 核心函数 ==========
void Init(void);              // 所有硬件初始化
void Funcation(void);         // 系统运行主循环
void Motor_Control_Update(void); // 10ms 周期 PID 闭环控制（TIM6 中断调用）

#endif
