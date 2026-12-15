#include "sys.h"
#include "usart.h"
#include "bsp_system.h"                  // USART_RX_BUF / USART_RX_STA 定义在 bsp_system.c
#include <string.h>                     // memcpy（控制台命令行取用）


//////////////////////////////////////////////////////////////////
//加入以下代码,支持printf函数,而不需要选择use MicroLIB
#if 1
#pragma import(__use_no_semihosting)
//标准库需要的支持函数
struct __FILE
{
	int handle;
};

FILE __stdout;
//定义_sys_exit()以避免使用半主机模式
void _sys_exit(int x)
{
	x = x;
}
// ============================================================
//  调试串口（USART1）发送：环形缓冲 + TXE 中断（非阻塞）
//
//  fputc 仅将字节写入内存缓冲，实际发送由中断完成。
//  若改为等待 TXE 发送完成，主循环中的 GPS 解析与状态打印
//  会阻塞整个主循环（此时 TIM6 控制中断仍在独立运行）。
// ============================================================
#define DBG_TX_RING_SIZE    1024u               // 必须为 2 的幂
#define DBG_TX_RING_MASK    (DBG_TX_RING_SIZE - 1u)

static uint8_t  s_dbg_tx[DBG_TX_RING_SIZE];
static volatile uint16_t s_dbg_head = 0;        // 生产者(printf)
static volatile uint16_t s_dbg_tail = 0;        // 消费者(TXE 中断)
static volatile uint32_t s_dbg_drop = 0;

int fputc(int ch, FILE *f)
{
    uint16_t next = (uint16_t)((s_dbg_head + 1u) & DBG_TX_RING_MASK);

    (void)f;
    if (next == s_dbg_tail) {
        // 缓冲已满：丢弃该字节并计数，不进入阻塞等待
        s_dbg_drop++;
        return ch;
    }
    s_dbg_tx[s_dbg_head] = (uint8_t)ch;
    s_dbg_head = next;
    USART_ITConfig(USART1, USART_IT_TXE, ENABLE);
    return ch;
}

uint32_t UART_GetDbgDropCount(void)
{
    return s_dbg_drop;
}

uint8_t UART_DbgPending(void)
{
    return (s_dbg_head != s_dbg_tail) ? 1u : 0u;
}

// USART1 中断里的发送处理（由 stm32f4xx_it.c 转发）
void UART_DbgIRQHandler(void)
{
    if ((USART1->CR1 & USART_CR1_TXEIE) != 0u &&
        USART_GetFlagStatus(USART1, USART_FLAG_TXE) != RESET) {
        if (s_dbg_tail != s_dbg_head) {
            USART1->DR = (uint16_t)s_dbg_tx[s_dbg_tail];
            s_dbg_tail = (uint16_t)((s_dbg_tail + 1u) & DBG_TX_RING_MASK);
        } else {
            USART_ITConfig(USART1, USART_IT_TXE, DISABLE);
        }
    }
}

// 取出一条完整控制台命令行（USART_RX_STA 的 bit15 表示收到 '\n'）
uint8_t UART_GetConsoleLine(char *buf, uint16_t len)
{
    uint16_t sta;
    uint16_t n;
    uint32_t primask;

    if (buf == 0 || len == 0u) return 0u;

    // 必须与 USART1 接收中断互斥：否则 memcpy 期间到达的字节会被随后的
    // USART_RX_STA = 0 丢掉，也可能读到半新半旧的撕裂行。
    primask = __get_PRIMASK();
    __disable_irq();

    sta = USART_RX_STA;
    if ((sta & 0x8000u) == 0u) {                // 还没收完整行
        if (!primask) __enable_irq();
        return 0u;
    }

    n = (uint16_t)(sta & 0x3FFFu);
    if (n > (uint16_t)(len - 1u)) n = (uint16_t)(len - 1u);

    memcpy(buf, USART_RX_BUF, n);
    buf[n] = '\0';
    USART_RX_STA = 0;

    if (!primask) __enable_irq();
    return 1u;
}

// 统一清除 USART 错误标志。ORE/FE/NE/PE 不清会一直挂住并静默丢字节。
void UART_ClearErrors(USART_TypeDef *USARTx, volatile uint32_t *err_count)
{
    uint32_t sr;
    uint32_t err = 0;

    if (USARTx == 0) return;

    sr = USARTx->SR;
    if ((sr & USART_FLAG_ORE) != 0u) err = 1u;
    else if ((sr & USART_FLAG_FE) != 0u) err = 1u;
    else if ((sr & USART_FLAG_NE) != 0u) err = 1u;
    else if ((sr & USART_FLAG_PE) != 0u) err = 1u;

    if (err == 0u) return;

    if (err_count != 0) (*err_count)++;

    // 清标志序列：读 SR 后读 DR。仅在确实出错时读 DR，避免把正常字节取走
    (void)USARTx->SR;
    (void)USARTx->DR;
}
#endif

#if EN_USART1_RX   //如果使能了接收
// USART_RX_BUF / USART_RX_STA 已统一移到 SYSTEM/bsp/bsp_system.c 定义

//初始化IO 串口1
//bound:波特率
void uart_init(u32 bound){
   //GPIO端口设置
  GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA,ENABLE); //使能GPIOA时钟
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1,ENABLE);//使能USART1时钟

	//串口1对应引脚复用映射
	GPIO_PinAFConfig(GPIOA,GPIO_PinSource9,GPIO_AF_USART1); //GPIOA9复用为USART1
	GPIO_PinAFConfig(GPIOA,GPIO_PinSource10,GPIO_AF_USART1); //GPIOA10复用为USART1

	//USART1端口配置
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9 | GPIO_Pin_10; //GPIOA9与GPIOA10
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;//复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	//速度50MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP; //推挽复用输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP; //上拉
	GPIO_Init(GPIOA,&GPIO_InitStructure); //初始化PA9，PA10

   //USART1 初始化设置
	USART_InitStructure.USART_BaudRate = bound;//波特率设置
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;//字长为8位数据格式
	USART_InitStructure.USART_StopBits = USART_StopBits_1;//一个停止位
	USART_InitStructure.USART_Parity = USART_Parity_No;//无奇偶校验位
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;//无硬件数据流控制
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	//收发模式
  USART_Init(USART1, &USART_InitStructure); //初始化串口1

  USART_Cmd(USART1, ENABLE);  //使能串口1

	USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);//开启相关中断

	//Usart1 NVIC 配置
  NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;//串口1中断通道
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=3;//抢占优先级3
	NVIC_InitStructure.NVIC_IRQChannelSubPriority =3;		//子优先级3
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;			//IRQ通道使能
	NVIC_Init(&NVIC_InitStructure);	//根据指定的参数初始化VIC寄存器、
}

#endif
