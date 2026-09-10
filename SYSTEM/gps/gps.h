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
// 主循环调用：从行队列取出待解析数据。返回 1 表示本次解析到一条 GGA 定位帧。
uint8_t GPS_Process(void);
// ISR 调用：收字节。只做“拼行 + 入队”，不做任何字符串解析。
void GPS_ProcessByte(uint8_t ch);

// 最近一次解析出有效定位(GGA)的系统节拍(time_ms)。0 = 从未定位。
// 用于数据有效期判定，不消耗任何标志。
uint32_t GPS_GetLastFixTick(void);
// 诊断计数：总行数 / 队列满丢弃行数 / 校验和错 / 格式错
void GPS_GetStats(uint16_t *lines, uint16_t *drops, uint16_t *bad_csum, uint16_t *bad_fmt);

#endif
