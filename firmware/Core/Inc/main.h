/* USER CODE BEGIN Header */
/* 主程序对外接口。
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

#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"

/* USER CODE BEGIN Includes */
#include "data_handler.h"
#include "string.h"
#include "stdio.h"
/* USER CODE END Includes */

/* USER CODE BEGIN ET */
/* USER CODE END ET */

/* USER CODE BEGIN EC */
/* USER CODE END EC */

/* USER CODE BEGIN EM */
/* USER CODE END EM */

void Error_Handler(void);

/* USER CODE BEGIN EFP */
/* USER CODE END EFP */

/* USER CODE BEGIN Private defines */
void UART_sendString(char *str);
void updateController_noUpdate(void);
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif
