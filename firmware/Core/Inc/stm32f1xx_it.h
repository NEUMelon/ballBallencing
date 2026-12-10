/* USER CODE BEGIN Header */
/* 中断入口声明。
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __STM32F1xx_IT_H
#define __STM32F1xx_IT_H

#ifdef __cplusplus
extern "C" {
#endif

/* USER CODE BEGIN Includes */
/* USER CODE END Includes */

/* USER CODE BEGIN ET */
/* USER CODE END ET */

/* USER CODE BEGIN EC */
/* USER CODE END EC */

/* USER CODE BEGIN EM */
/* USER CODE END EM */

void NMI_Handler(void);
void HardFault_Handler(void);
void MemManage_Handler(void);
void BusFault_Handler(void);
void UsageFault_Handler(void);
void DebugMon_Handler(void);
void SysTick_Handler(void);
void RCC_IRQHandler(void);
/* 正式演示使用。向量名称必须与启动文件一致；HAL 接收完成回调另在 main.c 实现。 */
void USART2_IRQHandler(void);
/* USER CODE BEGIN EFP */
/* USER CODE END EFP */

#ifdef __cplusplus
}
#endif

#endif
