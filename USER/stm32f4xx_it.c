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
#include "function.h"   // 用于在系统定时中断中调用 PID 闭环控制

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

/**
  * @brief  This function handles NMI exception.
  * @param  None
  * @retval None
  */
void NMI_Handler(void)
{
}

/**
  * @brief  This function handles Hard Fault exception.
  * @param  None
  * @retval None
  */
void HardFault_Handler(void)
{
  /* Go to infinite loop when Hard Fault exception occurs */
  while (1)
  {
  }
}

/**
  * @brief  This function handles Memory Manage exception.
  * @param  None
  * @retval None
  */
void MemManage_Handler(void)
{
  /* Go to infinite loop when Memory Manage exception occurs */
  while (1)
  {
  }
}

/**
  * @brief  This function handles Bus Fault exception.
  * @param  None
  * @retval None
  */
void BusFault_Handler(void)
{
  /* Go to infinite loop when Bus Fault exception occurs */
  while (1)
  {
  }
}

/**
  * @brief  This function handles Usage Fault exception.
  * @param  None
  * @retval None
  */
void UsageFault_Handler(void)
{
  /* Go to infinite loop when Usage Fault exception occurs */
  while (1)
  {
  }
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
#if SYSTEM_SUPPORT_OS
    OSIntEnter();
#endif
#if EN_USART1_RX
    u8 Res;

    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        Res = USART_ReceiveData(USART1);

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
#endif
#if SYSTEM_SUPPORT_OS
    OSIntExit();
#endif
}

/**
  * @brief  This function handles USART2 global interrupt request.
  *         超声波左路串口接收中断。
  * @param  None
  * @retval None
  */
void USART2_IRQHandler(void)
{
    if (USART_GetITStatus(ULTRASONIC_LEFT_USART, USART_IT_RXNE) != RESET)
    {
        Ultrasonic_ProcessByte(0, (uint8_t)USART_ReceiveData(ULTRASONIC_LEFT_USART));
    }
}

/**
  * @brief  This function handles USART3 global interrupt request.
  *         超声波中路串口接收中断。
  * @param  None
  * @retval None
  */
void USART3_IRQHandler(void)
{
    if (USART_GetITStatus(ULTRASONIC_CENTER_USART, USART_IT_RXNE) != RESET)
    {
        Ultrasonic_ProcessByte(1, (uint8_t)USART_ReceiveData(ULTRASONIC_CENTER_USART));
    }
}

/**
  * @brief  This function handles UART4 global interrupt request.
  *         超声波右路串口接收中断。
  * @param  None
  * @retval None
  */
void UART4_IRQHandler(void)
{
    if (USART_GetITStatus(ULTRASONIC_RIGHT_USART, USART_IT_RXNE) != RESET)
    {
        Ultrasonic_ProcessByte(2, (uint8_t)USART_ReceiveData(ULTRASONIC_RIGHT_USART));
    }
}

/**
  * @brief  This function handles UART5 global interrupt request.
  *         BNO085 串口接收中断。
  * @param  None
  * @retval None
  */
void UART5_IRQHandler(void)
{
    if (USART_GetITStatus(UART5, USART_IT_RXNE) != RESET)
    {
        BNO085_ProcessByte((uint8_t)USART_ReceiveData(UART5));
    }
}

/**
  * @brief  This function handles TIM6 global interrupt request.
  *         系统 10ms 定时中断，用于 PID 闭环控制。
  * @param  None
  * @retval None
  */
void TIM6_DAC_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM6, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM6, TIM_IT_Update);
        Motor_Control_Update();   // 每 10ms 执行一次速度闭环控制
        time_ms++;
    }
}
/**
  * @brief  This function handles USART6 global interrupt request.
  *         GPS 串口接收中断。
  * @param  None
  * @retval None
  */
void USART6_IRQHandler(void) {
    if (USART_GetITStatus(USART6, USART_IT_RXNE) != RESET) {
        uint8_t ch = USART_ReceiveData(USART6);
        
        // 如果收到换行符，表示一行结束，可以处理
        GPS_ProcessByte(ch);
    }
}

/**
  * @}
  */


/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
