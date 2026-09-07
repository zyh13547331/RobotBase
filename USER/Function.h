#ifndef __FUNCTION_H
#define __FUNCTION_H

#include "stm32f4xx.h"
#include "timer_config.h"
#include "motor_drive.h"
#include "pid_controller.h"

// ========== 对外暴露的变量 ==========
extern Motor_HandleTypeDef motor_left, motor_right;
extern PID_HandleTypeDef pid_left, pid_right;

// ========== 核心函数 ==========
void Init(void);              // 所有硬件初始化
void Funcation(void);         // 系统运行主循环
void Motor_Control_Update(void); // 10ms 周期 PID 闭环控制（TIM6 中断调用）

#endif
