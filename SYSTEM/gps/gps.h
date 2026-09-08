#ifndef __GPS_H
#define __GPS_H

#include "stm32f4xx.h"
#include <stdint.h>

typedef struct {
    uint8_t  fix;          // 定位状态: 0=无效, 1=单点定位, 2=差分定位
    float    latitude;     // 纬度 (度)
    float    longitude;    // 经度 (度)
    float    altitude;     // 海拔 (米)
    uint8_t  sat_num;      // 卫星数量
    float    speed;        // 速度 (节)
    float    course;       // 航向 (度)
    uint8_t  data_valid;   // 1=数据有效
} GPS_Data_t;

void GPS_Init(uint32_t baudrate);
uint8_t GPS_IsDataReady(void);
GPS_Data_t* GPS_GetData(void);
uint8_t GPS_Process(void);
void GPS_ProcessByte(uint8_t ch);

#endif
