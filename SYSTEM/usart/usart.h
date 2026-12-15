#ifndef __USART_H
#define __USART_H
#include "stdio.h"	
#include "stm32f4xx_conf.h"
#include "sys.h" 

#define USART_REC_LEN  			200  	//�����������ֽ��� 200
#define EN_USART1_RX 			1		//ʹ�ܣ�1��/��ֹ��0������1����
	  	
extern u8  USART_RX_BUF[USART_REC_LEN];  // ������ SYSTEM/bsp/bsp_system.c
extern u16 USART_RX_STA;                // ������ SYSTEM/bsp/bsp_system.c
//����봮���жϽ��գ��벻Ҫע�����º궨��?
void uart_init(u32 bound);

// ===== 调试�?USART1) 非阻塞发�?=====
// fputc 已改为写入发送环形缓�?+ TXE 中断，printf 不再阻塞主循环�?
// 缓冲满时丢弃该字节并计数（绝不长时间等硬件）�?
uint32_t UART_GetDbgDropCount(void);
uint8_t  UART_DbgPending(void);          // 1 = 还有数据未发�?
void     UART_DbgIRQHandler(void);       // USART1 中断内的 TXE 处理（由 it.c 转发�?

// 取出一条已经收完整的控制台命令行（�?\r\n 结尾）�?
// 返回 1 表示取到；buf 已补 '\0'。u16 USART_RX_STA 机制保持不变�?
uint8_t  UART_GetConsoleLine(char *buf, uint16_t len);

// 清除 USART 错误标志(ORE/FE/NE/PE)�?
// 这些标志不清就会静默丢字节，必须在中断里统一处理�?
// err_count 可为 0；只在确实发生错误时才读 DR（避免掽走好字节）�?
void     UART_ClearErrors(USART_TypeDef *USARTx, volatile uint32_t *err_count);

#endif


