#ifndef __DELAY_H
#define __DELAY_H 			   
#include <sys.h>	  

void delay_init(u8 SYSCLK);
void delay_ms(u16 nms);
void delay_us(u32 nus);

// 当前延时所用的时间基准（0=DWT 1=TIM4 2=软件循环），用于启动诊断
uint8_t delay_timebase(void);

#endif





























