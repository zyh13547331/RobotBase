#include "gps.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

// GPS 数据缓冲区
#define GPS_BUF_SIZE   256
static char gps_rx_buf[GPS_BUF_SIZE];
static uint16_t gps_rx_index = 0;
static uint8_t gps_data_ready = 0;

// 存储解析后的数据
GPS_Data_t gps_data;

// 内部 NMEA 解析函数（前向声明，供 GPS_Process 调用）
static uint8_t GPS_ParseNMEA(char *nmea_str);

// 初始化 USART6 (PG9-RX, PG14-TX)
void GPS_Init(uint32_t baudrate) {
    // 1. 使能时钟
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART6, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOG, ENABLE);

    // 2. 配置 GPIO (PG9-RX, PG14-TX)
    GPIO_InitTypeDef GPIO_InitStruct;
    GPIO_InitStruct.GPIO_Pin = GPIO_Pin_9 | GPIO_Pin_14;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStruct.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStruct.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_PinAFConfig(GPIOG, GPIO_PinSource9, GPIO_AF_USART6);
    GPIO_PinAFConfig(GPIOG, GPIO_PinSource14, GPIO_AF_USART6);
    GPIO_Init(GPIOG, &GPIO_InitStruct);

    // 3. 配置 USART6
    USART_InitTypeDef USART_InitStruct;
    USART_InitStruct.USART_BaudRate = baudrate;
    USART_InitStruct.USART_WordLength = USART_WordLength_8b;
    USART_InitStruct.USART_StopBits = USART_StopBits_1;
    USART_InitStruct.USART_Parity = USART_Parity_No;
    USART_InitStruct.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStruct.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART6, &USART_InitStruct);

    // 4. 使能接收中断
    USART_ITConfig(USART6, USART_IT_RXNE, ENABLE);

    // 5. 配置 NVIC
    NVIC_InitTypeDef NVIC_InitStruct;
    NVIC_InitStruct.NVIC_IRQChannel = USART6_IRQn;
    NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStruct.NVIC_IRQChannelSubPriority = 2;
    NVIC_InitStruct.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStruct);

    // 6. 使能 USART6
    USART_Cmd(USART6, ENABLE);

    // 7. 清空数据
    memset(&gps_data, 0, sizeof(GPS_Data_t));
}


// 检查是否有新的 GPS 数据行，并触发解析
uint8_t GPS_IsDataReady(void) {
    return gps_data_ready;
}

// 获取当前解析好的 GPS 数据
GPS_Data_t* GPS_GetData(void) {
    return &gps_data;
}

// 串口接收中断收到一个字节后调用（由 stm32f4xx_it.c 转发）
// 按行缓存，收到 '\n' 视为一行结束并置位就绪标志
void GPS_ProcessByte(uint8_t ch)
{
    if (ch == '\n')
    {
        gps_rx_buf[gps_rx_index] = '\0';   // 行结束，补字符串结束符
        gps_data_ready = 1;                // 标记有完整数据行待解析
        gps_rx_index = 0;
    }
    else if (gps_rx_index < GPS_BUF_SIZE - 1)
    {
        gps_rx_buf[gps_rx_index++] = (char)ch;
    }
    else
    {
        gps_rx_index = 0;                  // 缓冲满，丢弃并重新开始
    }
}

// 在 main 循环中调用，处理接收到的数据行
// 返回 1 表示刚解析到一条 GGA 定位帧（可用于触发一次上报）
uint8_t GPS_Process(void) {
    if (gps_data_ready) {
        gps_data_ready = 0;                    // 清除标志
        return GPS_ParseNMEA(gps_rx_buf);      // 尝试解析这一行数据
    }
    return 0;
}

// 从 NMEA 语句中提取字段；返回 1 表示是 GGA 定位帧
static uint8_t GPS_ParseNMEA(char *nmea_str) {
    uint8_t parsed = 0;
    // 1. 检查是否为 GGA 语句 (包含经纬度、海拔、卫星数)
    if (strstr(nmea_str, "$GNGGA") != NULL || strstr(nmea_str, "$GPGGA") != NULL) {
        parsed = 1;   // 定位帧
        char *ptr = nmea_str;
        int field = 0;
        char *token;
        
        // 按逗号分割
        token = strtok(ptr, ",");
        while (token != NULL) {
            switch (field) {
                case 2:  // 纬度
                    if (strlen(token) > 0) {
                        float v = atof(token);
                        int   d = (int)(v / 100.0f);                     // 整度 dd
                        gps_data.latitude = d + (v - d * 100) / 60.0f;   // 度 = dd + mm.mmmm/60
                    }
                    break;
                case 3:  // 北纬/南纬
                    if (strcmp(token, "S") == 0) gps_data.latitude = -gps_data.latitude;
                    break;
                case 4:  // 经度
                    if (strlen(token) > 0) {
                        float v = atof(token);
                        int   d = (int)(v / 100.0f);                     // 整度 dd
                        gps_data.longitude = d + (v - d * 100) / 60.0f;  // 度 = dd + mm.mmmm/60
                    }
                    break;
                case 5:  // 东经/西经
                    if (strcmp(token, "W") == 0) gps_data.longitude = -gps_data.longitude;
                    break;
                case 6:  // 定位状态
                    gps_data.fix = atoi(token);
                    break;
                case 7:  // 卫星数量
                    gps_data.sat_num = atoi(token);
                    break;
                case 9:  // 海拔
                    gps_data.altitude = atof(token);
                    break;
                default:
                    break;
            }
            field++;
            token = strtok(NULL, ",");
        }
        gps_data.data_valid = (gps_data.fix > 0) ? 1 : 0;
    }
    
    // 2. 检查是否为 RMC 语句 (包含速度、航向)
    else if (strstr(nmea_str, "$GNRMC") != NULL || strstr(nmea_str, "$GPRMC") != NULL) {
        char *ptr = nmea_str;
        int field = 0;
        char *token;
        
        token = strtok(ptr, ",");
        while (token != NULL) {
            switch (field) {
                case 7:  // 速度 (节)
                    if (strlen(token) > 0) gps_data.speed = atof(token);
                    break;
                case 8:  // 航向 (度)
                    if (strlen(token) > 0) gps_data.course = atof(token);
                    break;
                default:
                    break;
            }
            field++;
            token = strtok(NULL, ",");
        }
        gps_data.data_valid = (gps_data.fix > 0) ? 1 : 0;
    }
    return parsed;
}
