#ifndef __BSP_SYSTEM_H
#define __BSP_SYSTEM_H

// ============================================================
//  BSP 公共层（Board Support Package）
//
//  这是全工程唯一的"公共头文件入口"：
//    - 应用/任务代码只需 #include "bsp_system.h"
//    - 全局对象（电机/PID/轮控/系统节拍/串口错误计数）的
//      定义集中在 bsp_system.c，声明集中在本文件
//
//  分层约定：
//    BSP 层   bsp_system  <- 汇编底层头文件 + 全局对象 + 公共宏
//    驱动层   SYSTEM/*    <- 各外设模块，只依赖 stm32f4xx.h
//    应用层   USER/*      <- 初始化、任务、控制拍，依赖 bsp_system.h
//
//  新增模块时：驱动头文件加到底下的 "驱动模块" 区，
//              全局对象定义加到 bsp_system.c，声明加到底下 "全局对象" 区。
// ============================================================

// ---------------- 芯片与标准库 ----------------
#include "stm32f4xx.h"
#include "stm32f4xx_conf.h"

// ---------------- 基础系统 ----------------
#include "sys.h"           // 位带、WFI/中断开关
#include "delay.h"         // delay_us/delay_ms（DWT/TIM4 基准，不碰 SysTick）

// ---------------- 驱动模块 ----------------
#include "timer_config.h"  // 定时器/引脚/控制周期（time_ms 声明）
#include "usart.h"         // 调试串口与错误清理
#include "motor_drive.h"   // 电机 PWM/方向/编码器
#include "pid_controller.h"// PID
#include "motor_control.h" // 轮控（测速/低通/安全停车）
#include "ultrasonic.h"    // HC-SR04
#include "bno085.h"        // 姿态传感器
#include "gps.h"           // GPS
#include "comm.h"          // RDK X5 通信
#include "comm_protocol.h" // 帧协议
#include "power_mon.h"     // 电池电压 / GPS 电源
#include "chassis.h"       // 底盘安全监督器
#include "fault_log.h"     // 故障记录 / 看门狗
#include "perf_mon.h"      // ISR 耗时 / 栈水位

// ============================================================
//  全局对象（定义在 bsp_system.c）
//  这些是所有任务与中断共享的长生命周期状态，
//  集中在此便于统一查看"谁在读写"，避免散落各文件。
// ============================================================

// 电机 / PID / 轮速控制（左、右）
extern Motor_HandleTypeDef  motor_left,  motor_right;
extern PID_HandleTypeDef    pid_left,    pid_right;
extern WheelCtrl_t          wheel_left,  wheel_right;

// 系统节拍：TIM6 ISR 每 CTRL_TICK_MS 加 1，单调递增
// （声明在 timer_config.h，定义在 bsp_system.c；本头文件已包含 timer_config.h）

// 串口错误计数（ORE/FE/NE/PE），由 stm32f4xx_it.c 的 ISR 累加
extern volatile uint32_t    g_uart1_err, g_uart5_err, g_uart6_err;

// USART1 控制台行缓冲（ISR 写、UART_GetConsoleLine 读，跨文件共享）
// 长度宏 USART_REC_LEN 在 usart.h
extern u8  USART_RX_BUF[];
extern u16 USART_RX_STA;

#endif
