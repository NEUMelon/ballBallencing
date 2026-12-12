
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"

#include "data_handler.h"
#include "string.h"
#include "stdio.h"

void Error_Handler(void);

void UART_sendString(char *str);
void safeShutdownProcedure(void);
void SendPIDValues(DataHandler *handler);
void updateController_noUpdate(void);
void initHC();
void HC05_SendCommand(UART_HandleTypeDef *hc05_uart, const char *cmd);

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
