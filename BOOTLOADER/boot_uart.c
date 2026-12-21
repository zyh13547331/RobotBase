#include "boot_uart.h"

#include "stm32f4xx.h"

// ============================================================
//  Bootloader 的最小串口/时间驱动（不依赖 FreeRTOS / app 模块）
//  USART2 只收 OTA 帧；USART1 打印启动日志（阻塞发送，字节很少）
// ============================================================

#define BOOT_RX_RING_SIZE   256u
#define BOOT_RX_RING_MASK   (BOOT_RX_RING_SIZE - 1u)

static volatile uint8_t  s_rx_buf[BOOT_RX_RING_SIZE];
static volatile uint16_t s_rx_head = 0u;
static volatile uint16_t s_rx_tail = 0u;
static volatile uint32_t s_rx_overflow = 0u;
static volatile uint32_t s_ms = 0u;

// ---------------- IWDG（App 复位后可能仍在运行）----------------
// IWDG->PR=6 -> LSI/256，RLR=4095 -> 约 26s（LSI 40kHz）。
// 若 IWDG 本来没使能，写这些寄存器/喂狗键也不会启动看门狗。
void BootWdg_Extend(void)
{
    uint32_t guard;

    // GD32 FWDGT 必须先写 0xCCCC 启动计数器，再写 0x5555 才允许改
    // PSC/RLD（参考 GD32 fwdgt_config 的顺序）；硬件复位后看门狗可能
    // 处于未启动状态，直接等 PUD/RUD 会一直卡住，Bootloader 完全没输出。
    IWDG->KR = 0xCCCCu;    /* 启动看门狗（若未启动） */
    IWDG->KR = 0x5555u;    /* 解除 PR/RLR 写保护 */
    IWDG->PR = 0x0006u;    /* 256 分频 */
    guard = 0x000FFFFFu;
    while ((IWDG->SR & 0x1u) != 0u && guard > 0u) {
        guard--;
    }
    IWDG->RLR = 0x0FFFu;   /* 4095 -> 约 26s */
    guard = 0x000FFFFFu;
    while ((IWDG->SR & 0x2u) != 0u && guard > 0u) {
        guard--;
    }
    IWDG->KR = 0xAAAAu;    /* 重装计数 */
}

void BootWdg_Refresh(void)
{
    IWDG->KR = 0xAAAAu;
}

// ---------------- SysTick 1ms ----------------
void BootTime_Init(void)
{
    s_ms = 0u;
    SysTick->CTRL = 0u;
    SysTick->LOAD = (uint32_t)(SystemCoreClock / 1000u) - 1u;
    SysTick->VAL = 0u;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk |
                    SysTick_CTRL_TICKINT_Msk |
                    SysTick_CTRL_ENABLE_Msk;
}

void SysTick_Handler(void)
{
    s_ms++;
}

uint32_t Boot_Millis(void)
{
    return s_ms;
}

void Boot_DelayMs(uint32_t ms)
{
    uint32_t start = s_ms;
    while ((uint32_t)(s_ms - start) < ms) {
        BootWdg_Refresh();
        __NOP();
    }
}

// ---------------- USART2 OTA 通道 ----------------
static void boot_usart2_init(uint32_t baud)
{
    GPIO_InitTypeDef  gpio;
    USART_InitTypeDef u;
    NVIC_InitTypeDef  nvic;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource2, GPIO_AF_USART2);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource3, GPIO_AF_USART2);

    gpio.GPIO_Pin   = GPIO_Pin_2 | GPIO_Pin_3;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &gpio);

    u.USART_BaudRate            = baud;
    u.USART_WordLength          = USART_WordLength_8b;
    u.USART_StopBits            = USART_StopBits_1;
    u.USART_Parity              = USART_Parity_No;
    u.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    u.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART2, &u);

    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
    nvic.NVIC_IRQChannel                   = USART2_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority        = 1;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);
    USART_Cmd(USART2, ENABLE);
}

void BootUart_Init(uint32_t baud)
{
    s_rx_head = 0u;
    s_rx_tail = 0u;
    s_rx_overflow = 0u;
    boot_usart2_init(baud);
}

void USART2_IRQHandler(void)
{
    uint32_t sr = USART2->SR;
    uint32_t dr;

    if ((sr & (USART_FLAG_ORE | USART_FLAG_FE | USART_FLAG_NE | USART_FLAG_PE)) != 0u) {
        // 清错误标志：读 SR 再读 DR；读出的字节丢弃
        (void)USART2->DR;
    }
    if ((USART2->SR & USART_FLAG_RXNE) != 0u) {
        dr = USART2->DR;
        {
            uint16_t next = (uint16_t)((s_rx_head + 1u) & BOOT_RX_RING_MASK);
            if (next != s_rx_tail) {
                s_rx_buf[s_rx_head] = (uint8_t)(dr & 0xFFu);
                s_rx_head = next;
            } else {
                s_rx_overflow++;
            }
        }
    }
}

void BootUart_WriteByte(uint8_t b)
{
    uint32_t guard = 0u;
    while (USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET) {
        if (++guard > 2000000u) return;
    }
    USART_SendData(USART2, b);
}

void BootUart_Write(const uint8_t *data, uint16_t len)
{
    uint16_t i;
    for (i = 0u; i < len; i++) {
        BootUart_WriteByte(data[i]);
    }
    // 等最后一个字节真正移出（回复后马上复位时尤其重要）
    {
        uint32_t guard = 0u;
        while (USART_GetFlagStatus(USART2, USART_FLAG_TC) == RESET) {
            if (++guard > 2000000u) return;
        }
    }
}

uint8_t BootUart_ReadByte(uint8_t *out)
{
    if (out == 0 || s_rx_tail == s_rx_head) {
        return 0u;
    }
    *out = s_rx_buf[s_rx_tail];
    s_rx_tail = (uint16_t)((s_rx_tail + 1u) & BOOT_RX_RING_MASK);
    return 1u;
}

uint32_t BootUart_RxOverflowCount(void)
{
    return s_rx_overflow;
}

// ---------------- USART1 调试口（TX 阻塞） ----------------
static void boot_usart1_init(uint32_t baud)
{
    GPIO_InitTypeDef  gpio;
    USART_InitTypeDef u;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource9, GPIO_AF_USART1);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_USART1);

    gpio.GPIO_Pin   = GPIO_Pin_9 | GPIO_Pin_10;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &gpio);

    u.USART_BaudRate            = baud;
    u.USART_WordLength          = USART_WordLength_8b;
    u.USART_StopBits            = USART_StopBits_1;
    u.USART_Parity              = USART_Parity_No;
    u.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    u.USART_Mode                = USART_Mode_Tx;
    USART_Init(USART1, &u);
    USART_Cmd(USART1, ENABLE);
}

void BootDbg_Init(uint32_t baud)
{
    boot_usart1_init(baud);
}

void BootDbg_Write(const char *s)
{
    if (s == 0) return;
    while (*s != '\0') {
        uint32_t guard = 0u;
        while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET) {
            if (++guard > 2000000u) return;
        }
        USART_SendData(USART1, (uint8_t)(*s));
        s++;
    }
}

void BootDbg_Puts(const char *s)
{
    BootDbg_Write(s);
}

void BootDbg_PutU32(uint32_t v)
{
    char      buf[12];
    uint32_t  i = 0u;
    if (v == 0u) {
        BootDbg_Write("0");
        return;
    }
    while (v > 0u && i < sizeof(buf) - 1u) {
        buf[i++] = (char)('0' + (v % 10u));
        v /= 10u;
    }
    while (i > 0u) {
        uint8_t  guard = 0u;
        while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET) {
            if (++guard > 200) break;
        }
        USART_SendData(USART1, (uint8_t)buf[--i]);
    }
}

void BootDbg_PutHex32(uint32_t v)
{
    static const char hex[] = "0123456789ABCDEF";
    int i;
    BootDbg_Write("0x");
    for (i = 28; i >= 0; i -= 4) {
        uint8_t  guard = 0u;
        while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET) {
            if (++guard > 200) break;
        }
        USART_SendData(USART1, (uint8_t)hex[(v >> i) & 0xFu]);
    }
}
