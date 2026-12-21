#ifndef __BOOT_UART_H
#define __BOOT_UART_H

#include <stdint.h>

// 启动/时间基准（SysTick 1ms 中断）
void     BootTime_Init(void);
uint32_t Boot_Millis(void);
void     Boot_DelayMs(uint32_t ms);

// App 使能了 IWDG(1s)，软件复位后 IWDG 可能仍在跑；Bootloader 启动时
// 把它的超时拉长到 ~26s，并在主循环/会话循环里持续喂狗。
void     BootWdg_Extend(void);
void     BootWdg_Refresh(void);

// USART2: X5 OTA 通道（PA2=TX, PA3=RX），115200 8N1，RXNE 中断 + 环形缓冲
void     BootUart_Init(uint32_t baud);
void     BootUart_Write(const uint8_t *data, uint16_t len);
void     BootUart_WriteByte(uint8_t b);
uint8_t  BootUart_ReadByte(uint8_t *out);
uint32_t BootUart_RxOverflowCount(void);

// USART1: 调试口（PA9=TX, PA10=RX），只做阻塞发送，不干扰 X5 协议
void     BootDbg_Init(uint32_t baud);
void     BootDbg_Write(const char *s);
void     BootDbg_Puts(const char *s);
void     BootDbg_PutU32(uint32_t v);
void     BootDbg_PutHex32(uint32_t v);

#endif /* __BOOT_UART_H */
