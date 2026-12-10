/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f1xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "data_handler.h"
#include "string.h"
#include "stdio.h"
/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/

/* USER CODE BEGIN Private defines */
/* 正式演示使用 updateController_noUpdate 和 UART_sendString，分别负责分发与回报。
 * updateController 是按新数据标志触发的备用入口。HC05 是其他配置的串口接口；
 * updateController_Task 只在旧的注释稿出现。其余诊断接口的调用依据见 main.c。 */
void UART_receive_Data(char* data,uint16_t size);
void UART_send_Data(char* data);
void UART_sendString(char *str);
void UART_send_Char(char data);
void UART_sendNumber(int32_t TxNumber);
void updateController(void);
void safeShutdownProcedure(void);
void SendPIDValues(DataHandler* handler);
void updateController_noUpdate(void);
void initHC();
void HC05_SendCommand(UART_HandleTypeDef *hc05_uart, const char *cmd);
void updateController_Task(void *parameters);
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
