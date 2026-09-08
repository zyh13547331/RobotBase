#ifndef __BNO085_H
#define __BNO085_H

#include "stm32f4xx.h"
#include <stdint.h>

// 结构体：BNO085 姿态数据（欧拉角 度）
typedef struct {
    float yaw;      // 偏航角   -180 ~ 180
    float pitch;    // 俯仰角   -90 ~ 90
    float roll;     // 横滚角   -180 ~ 180
    float qx, qy, qz, qw; // 四元数
    uint8_t data_ready;    // 1: 有新数据
} BNO085_Data_t;

// 初始化 BNO085 (USART5)
void BNO085_Init(void);

// 获取最新数据（非阻塞）
// 返回 1 表示有新的有效数据，0 表示无
uint8_t BNO085_GetData(BNO085_Data_t* data);

// 串口中断收到字节后调用，由 stm32f4xx_it.c 转发
void BNO085_ProcessByte(uint8_t byte);

// 在主循环中调用处理接收（如果不用中断，也可以轮询，但推荐中断方式）
void BNO085_Update(void);

#endif
