#include "bsp_system.h"

// ============================================================
//  全局对象统一定义
//
//  ⚠ 只在这里定义一次。其它文件一律通过 bsp_system.h 的
//    extern 声明访问，不要再各自定义同名变量。
// ============================================================

// 电机 / PID / 轮速控制（左、右）
Motor_HandleTypeDef motor_left, motor_right;
PID_HandleTypeDef   pid_left,   pid_right;
WheelCtrl_t         wheel_left, wheel_right;

// 系统节拍：TIM6 ISR 每 CTRL_TICK_MS 加 1，单调递增、永不回零
volatile uint32_t   time_ms = 0;

// 串口错误计数（ORE/FE/NE/PE）；不清标志会静默丢字节
volatile uint32_t   g_uart1_err = 0;
volatile uint32_t   g_uart5_err = 0;
volatile uint32_t   g_uart6_err = 0;

// USART1 控制台行缓冲：USART1 ISR 写入，UART_GetConsoleLine() 读出
u8  USART_RX_BUF[USART_REC_LEN];
u16 USART_RX_STA = 0;
