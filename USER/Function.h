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

// ========== 对外暴露的变量 ==========
extern Motor_HandleTypeDef motor_left, motor_right;
extern PID_HandleTypeDef pid_left, pid_right;
extern uint32_t time_ms;  // 系统运行时间（毫秒）

// ========== 核心函数 ==========
void Init(void);              // 所有硬件初始化
void Funcation(void);         // 系统运行主循环
void Motor_Control_Update(void); // 10ms 周期 PID 闭环控制（TIM6 中断调用）

#endif
