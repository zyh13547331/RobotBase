#ifndef __ULTRASONIC_H
#define __ULTRASONIC_H

#include "stm32f4xx.h"
#include <stdint.h>

// ================== 硬件配置 ==================
// 三个超声波的串口句柄
#define ULTRASONIC_LEFT_USART      USART2
#define ULTRASONIC_CENTER_USART    USART3
#define ULTRASONIC_RIGHT_USART     UART4

// 对应的RX引脚
// LEFT: PA3
// CENTER: PB11
// RIGHT: PC11

// ================== 函数声明 ==================

// 初始化三个超声波模块（串口配置 + 中断使能）
void Ultrasonic_Init(void);

// 获取指定模块的距离（单位：毫米）
// index: 0=左, 1=中, 2=右
// 返回值: 距离值（mm），若返回 0xFFFF 表示无效数据或超时
uint16_t Ultrasonic_GetDistance(uint8_t index);

// 串口中断收到字节后调用，由 stm32f4xx_it.c 转发
void Ultrasonic_ProcessByte(uint8_t index, uint8_t byte);

// 更新三个模块的数据（建议在主循环中每 50ms 调用一次）
void Ultrasonic_Update(void);

#endif
