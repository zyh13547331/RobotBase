/**
  ******************************************************************************
  * @file    Project/STM32F4xx_StdPeriph_Templates/stm32f4xx_it.c
  * @author  MCD Application Team
  * @version V1.4.0
  * @date    04-August-2014
  * @brief   Main Interrupt Service Routines.
  *          This file provides template for all exceptions handler and
  *          peripherals interrupt service routine.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; COPYRIGHT 2014 STMicroelectronics</center></h2>
  *
  * Licensed under MCD-ST Liberty SW License Agreement V2, ("the "License");
  * You may not use this file except in compliance with the License.
  * You may obtain a copy of the License at:
  *
  *        http://www.st.com/software_license_agreement_liberty_v2
  *
  * Unless required by applicable law or agreed to in writing, software
  * distributed under the License is distributed on an "AS IS" BASIS,
  * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
  * See the License for the specific language governing permissions and
  * limitations under the License.
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_it.h"
#include "function.h"   // 用于在系统定时中断中调用安全评估/PID 闭环控制
#include "usart.h"      // UART_ClearErrors / UART_DbgIRQHandler / 控制台缓冲
#include "chassis.h"
#include "fault_log.h"
#include "perf_mon.h"

// 串口错误计数（ORE/FE/NE/PE）；这些标志不清就会静默丢字节
volatile uint32_t g_uart1_err = 0;
volatile uint32_t g_uart5_err = 0;
volatile uint32_t g_uart6_err = 0;

// 异常处理统一入口（先关功率级，再记录现场）
void HardFault_Handler_C(uint32_t *stack);
void MemManage_Handler_C(uint32_t *stack);
void BusFault_Handler_C(uint32_t *stack);
void UsageFault_Handler_C(uint32_t *stack);

/** @addtogroup Template_Project
  * @{
  */

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
/* Private function prototypes -----------------------------------------------*/
/* Private functions ---------------------------------------------------------*/

/******************************************************************************/
/*            Cortex-M4 Processor Exceptions Handlers                         */
/******************************************************************************/

// ============================================================
//  异常处理
//
//  关键点：CPU 进入异常后，TIM1 外设【仍然会继续输出最后一次 PWM】，
//         方向 GPIO 也保持原状态。所以异常里第一件事必须是关功率级，
//         而不是死循环等人工断电。
//
//  这里刻意不依赖任何中断/主循环/状态机，只做寄存器级动作，
//  保证即使是栈损坏、总线错误这类故障也能执行到。
// ============================================================
static void Fault_Common(FaultCode_t code, uint32_t *stack)
{
    uint32_t pc = 0;
    uint32_t lr = 0;
    volatile uint32_t i;

    // 1) 先关功率级：PWM 比较值归零 + 方向脚归零
    Motor_SafeStop(&motor_left);
    Motor_SafeStop(&motor_right);

    // 2) 记录现场（压栈帧：R0 R1 R2 R3 R12 LR PC xPSR）
    if (stack != 0) {
        lr = stack[5];
        pc = stack[6];
    }
    FaultLog_Record(code, pc, lr, SCB->CFSR);

    // 3) 锁存故障（下次启动不允许自动恢复运动）
    Chassis_LatchFault((uint8_t)code);

    // 4) 给调试器一点现场捕获时间，然后复位。
    //    若 IWDG 已使能，也可能在到达这里之前就已复位。
    for (i = 0; i < 200000u; i++) {
        __NOP();
    }
    NVIC_SystemReset();

    while (1) { }   // 不会到达
}

/* 通过压栈帧取误差现场：裸函数取出 MSP/PSP 后转交给 C 函数 */
__asm void HardFault_Handler(void)
{
    IMPORT  HardFault_Handler_C
    TST     LR, #4
    ITE     EQ
    MRSEQ   R0, MSP
    MRSNE   R0, PSP
    B       HardFault_Handler_C
}

__asm void MemManage_Handler(void)
{
    IMPORT  MemManage_Handler_C
    TST     LR, #4
    ITE     EQ
    MRSEQ   R0, MSP
    MRSNE   R0, PSP
    B       MemManage_Handler_C
}

__asm void BusFault_Handler(void)
{
    IMPORT  BusFault_Handler_C
    TST     LR, #4
    ITE     EQ
    MRSEQ   R0, MSP
    MRSNE   R0, PSP
    B       BusFault_Handler_C
}

__asm void UsageFault_Handler(void)
{
    IMPORT  UsageFault_Handler_C
    TST     LR, #4
    ITE     EQ
    MRSEQ   R0, MSP
    MRSNE   R0, PSP
    B       UsageFault_Handler_C
}

void HardFault_Handler_C(uint32_t *stack)  { Fault_Common(FAULT_HARDFAULT,  stack); }
void MemManage_Handler_C(uint32_t *stack)  { Fault_Common(FAULT_MEMMANAGE,  stack); }
void BusFault_Handler_C(uint32_t *stack)   { Fault_Common(FAULT_BUSFAULT,   stack); }
void UsageFault_Handler_C(uint32_t *stack) { Fault_Common(FAULT_USAGEFAULT, stack); }

/**
  * @brief  This function handles NMI exception.
  * @param  None
  * @retval None
  */
void NMI_Handler(void)
{
    Fault_Common(FAULT_NMI, 0);
}

/**
  * @brief  This function handles SVCall exception.
  * @param  None
  * @retval None
  */
void SVC_Handler(void)
{
}

/**
  * @brief  This function handles Debug Monitor exception.
  * @param  None
  * @retval None
  */
void DebugMon_Handler(void)
{
}

/**
  * @brief  This function handles PendSVC exception.
  * @param  None
  * @retval None
  */
void PendSV_Handler(void)
{
}

/**
  * @brief  This function handles SysTick Handler.
  * @param  None
  * @retval None
  */
void SysTick_Handler(void)
{

}

/******************************************************************************/
/*                 STM32F4xx Peripherals Interrupt Handlers                   */
/*  Add here the Interrupt Handler for the used peripheral(s) (PPP), for the  */
/*  available peripheral interrupt handler's name please refer to the startup */
/*  file (startup_stm32f4xx.s).                                               */
/******************************************************************************/

/**
  * @brief  This function handles USART1 global interrupt request.
  *         串口 1 接收中断。
  * @param  None
  * @retval None
  */
void USART1_IRQHandler(void)
{
    uint32_t t0 = PERF_ISR_ENTER();

    // 发送：非阻塞环形缓冲（printf 不再死等硬件）
    UART_DbgIRQHandler();

#if SYSTEM_SUPPORT_OS
    OSIntEnter();
#endif
#if EN_USART1_RX
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        u8 Res;
        Res = (u8)USART_ReceiveData(USART1);

        if ((USART_RX_STA & 0x8000) == 0)
        {
            if (USART_RX_STA & 0x4000)
            {
                if (Res != 0x0a)
                {
                    USART_RX_STA = 0;
                }
                else
                {
                    USART_RX_STA |= 0x8000;
                }
            }
            else
            {
                if (Res == 0x0d)
                {
                    USART_RX_STA |= 0x4000;
                }
                else
                {
                    USART_RX_BUF[USART_RX_STA & 0X3FFF] = Res;
                    USART_RX_STA++;
                    if (USART_RX_STA > (USART_REC_LEN - 1))
                    {
                        USART_RX_STA = 0;
                    }
                }
            }
        }
    }
    // 错误标志必须清除，否则后续字节会被静默丢弃
    UART_ClearErrors(USART1, &g_uart1_err);
#endif
#if SYSTEM_SUPPORT_OS
    OSIntExit();
#endif

    PERF_ISR_EXIT(PERF_ID_USART1, t0);
}

/**
  * @brief  HC-SR04 超声波改为 TIM4 输入捕获（见下方 TIM4_IRQHandler）。
  *         原三路超声波串口(USART2/USART3/UART4)已释放；
  *         其中 USART2 已改作 RDK X5 双向通信（见 USART2_IRQHandler）。
  * @param  None
  * @retval None
  */
void TIM4_IRQHandler(void)
{
    uint32_t t0 = PERF_ISR_ENTER();
    Ultrasonic_TimerIRQ();   // 三路 HC-SR04 Echo 捕获（PD12/13/14 -> TIM4_CH1/2/3）
    PERF_ISR_EXIT(PERF_ID_TIM4, t0);
}
/**
  * @brief  This function handles UART5 global interrupt request.
  *         BNO085 串口接收中断。
  * @param  None
  * @retval None
  */
void UART5_IRQHandler(void)
{
    uint32_t t0 = PERF_ISR_ENTER();

    if (USART_GetITStatus(UART5, USART_IT_RXNE) != RESET)
    {
        BNO085_ProcessByte((uint8_t)USART_ReceiveData(UART5));
    }
    UART_ClearErrors(UART5, &g_uart5_err);

    PERF_ISR_EXIT(PERF_ID_UART5, t0);
}

/**
  * @brief  This function handles TIM6 global interrupt request.
  *         100Hz 控制拍：安全评估 -> 闭环控制 -> 系统节拍。
  *
  *  顺序很关键：Chassis_Update() 必须先行，失联/急停/障碍/传感器过期
  *  都在这里判定并直接落到安全状态，不经过主循环。
  * @param  None
  * @retval None
  */
void TIM6_DAC_IRQHandler(void)
{
    uint32_t t0 = PERF_ISR_ENTER();

    if (TIM_GetITStatus(TIM6, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM6, TIM_IT_Update);

        Timer_TickHook();          // DWT 实测控制周期（等价于示波器量周期）
        time_ms++;                 // 系统节拍（单调递增）
        Chassis_Update();          // 100Hz 安全评估 + 目标斜坡/限速
        Motor_Control_Update();    // 仅 RUN 状态输出 PWM，其余状态安全停车

        // 注意：控制中断【不】喂看门狗。
        // 喂狗只由主循环 Watchdog_LoopPass() 负责，这样主循环卡死才能被复位。
    }

    PERF_ISR_EXIT(PERF_ID_TIM6, t0);
}
/**
  * @brief  This function handles USART6 global interrupt request.
  *         GPS 串口接收中断。
  * @param  None
  * @retval None
  */
void USART6_IRQHandler(void) {
    uint32_t t0 = PERF_ISR_ENTER();

    if (USART_GetITStatus(USART6, USART_IT_RXNE) != RESET) {
        // 只做拼行入队，不做任何字符串/浮点解析（解析在主循环）
        GPS_ProcessByte((uint8_t)USART_ReceiveData(USART6));
    }
    UART_ClearErrors(USART6, &g_uart6_err);

    PERF_ISR_EXIT(PERF_ID_USART6, t0);
}

/**
  * @brief  This function handles USART2 global interrupt request.
  *         RDK通信串口接收中断。
  * @param  None
  * @retval None
  */
void USART2_IRQHandler(void) {
    uint32_t t0 = PERF_ISR_ENTER();
    // RDK X5 通信：TXE 非阻塞发送 + IDLE 时把 DMA 新收的字节搬进软件环
    Comm_IRQHandler();
    PERF_ISR_EXIT(PERF_ID_USART2, t0);
}

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
