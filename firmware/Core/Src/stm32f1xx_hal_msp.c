/* USER CODE BEGIN Header */
/* 外设时钟、引脚复用和中断配置。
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

#include "main.h"
/* USER CODE BEGIN Includes */
/* USER CODE END Includes */

/* USER CODE BEGIN TD */
/* USER CODE END TD */

/* USER CODE BEGIN Define */
/* USER CODE END Define */

/* USER CODE BEGIN Macro */
/* USER CODE END Macro */

/* USER CODE BEGIN PV */
/* USER CODE END PV */

/* USER CODE BEGIN PFP */
/* USER CODE END PFP */

/* USER CODE BEGIN ExternalFunctions */
/* USER CODE END ExternalFunctions */

/* USER CODE BEGIN 0 */
/* USER CODE END 0 */

/* 正式演示使用。上电 HAL_Init 回调本工程入口，打开 AFIO/PWR 时钟，设置中断优先级和调试引脚复用，再返回 HAL。 */
void HAL_MspInit(void)
{

  /* USER CODE BEGIN MspInit 0 */
  /* USER CODE END MspInit 0 */

  __HAL_RCC_AFIO_CLK_ENABLE();
  __HAL_RCC_PWR_CLK_ENABLE();

  HAL_NVIC_SetPriority(PendSV_IRQn, 15, 0);

  HAL_NVIC_SetPriority(RCC_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(RCC_IRQn);

  /* 关闭 JTAG 调试端口，保留 SWD 下载与调试接口。 */
  __HAL_AFIO_REMAP_SWJ_NOJTAG();

  /* USER CODE BEGIN MspInit 1 */
  /* USER CODE END MspInit 1 */
}

/* 其他模式使用。I2C2 启用时，HAL 回调此处配置 PB10/PB11 和外设时钟；正式 main 跳过 I2C2。 */
void HAL_I2C_MspInit(I2C_HandleTypeDef* hi2c)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(hi2c->Instance==I2C2)
  {
    /* USER CODE BEGIN I2C2_MspInit 0 */
    /* USER CODE END I2C2_MspInit 0 */

    __HAL_RCC_GPIOB_CLK_ENABLE();
    /* 引脚复用：PB10 对应 I2C2_SCL，PB11 对应 I2C2_SDA。 */
    GPIO_InitStruct.Pin = GPIO_PIN_10|GPIO_PIN_11;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    __HAL_RCC_I2C2_CLK_ENABLE();
    /* USER CODE BEGIN I2C2_MspInit 1 */
    /* USER CODE END I2C2_MspInit 1 */

  }

}

/* 用途待核实。对应外设的 HAL 反初始化路径会回调此处释放资源；正式 main 没有调用该反初始化流程。 */
void HAL_I2C_MspDeInit(I2C_HandleTypeDef* hi2c)
{
  if(hi2c->Instance==I2C2)
  {
    /* USER CODE BEGIN I2C2_MspDeInit 0 */
    /* USER CODE END I2C2_MspDeInit 0 */

    __HAL_RCC_I2C2_CLK_DISABLE();

    /* 引脚复用：PB10 对应 I2C2_SCL，PB11 对应 I2C2_SDA。 */
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_10);

    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_11);

    /* USER CODE BEGIN I2C2_MspDeInit 1 */
    /* USER CODE END I2C2_MspDeInit 1 */
  }

}

/* 正式演示使用（启动配置）。HAL_TIM_Base_Init 为 TIM1 调用此处开时钟；TIM2 的时钟在 Servo_Init 中单独开启。 */
void HAL_TIM_Base_MspInit(TIM_HandleTypeDef* htim_base)
{
  if(htim_base->Instance==TIM1)
  {
    /* USER CODE BEGIN TIM1_MspInit 0 */
    /* USER CODE END TIM1_MspInit 0 */

    __HAL_RCC_TIM1_CLK_ENABLE();
    /* USER CODE BEGIN TIM1_MspInit 1 */
    /* USER CODE END TIM1_MspInit 1 */

  }

}

/* 用途待核实。对应外设的 HAL 反初始化路径会回调此处释放资源；正式 main 没有调用该反初始化流程。 */
void HAL_TIM_Base_MspDeInit(TIM_HandleTypeDef* htim_base)
{
  if(htim_base->Instance==TIM1)
  {
    /* USER CODE BEGIN TIM1_MspDeInit 0 */
    /* USER CODE END TIM1_MspDeInit 0 */

    __HAL_RCC_TIM1_CLK_DISABLE();
    /* USER CODE BEGIN TIM1_MspDeInit 1 */
    /* USER CODE END TIM1_MspDeInit 1 */
  }

}

/* 正式演示使用。main 的 HAL_UART_Init 在初始化 huart2 时回调到此：给 USART2 供时钟、设 PA2/TX 和 PA3/RX、使能 USART2_IRQn。
 * NVIC 放行中断后，还需 main 用 HAL_UART_Receive_IT 登记接收缓冲区并让外设产生 RXNE 中断。USART1 分支供其他配置。 */
void HAL_UART_MspInit(UART_HandleTypeDef* huart)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(huart->Instance==USART1)
  {
    /* USER CODE BEGIN USART1_MspInit 0 */
    /* USER CODE END USART1_MspInit 0 */

    __HAL_RCC_USART1_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /* 引脚复用：PA9 对应 USART1_TX，PA10 对应 USART1_RX。 */
    GPIO_InitStruct.Pin = GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* USER CODE BEGIN USART1_MspInit 1 */
    /* USER CODE END USART1_MspInit 1 */
  }
  else if(huart->Instance==USART2)
  {
    /* USER CODE BEGIN USART2_MspInit 0 */
    /* USER CODE END USART2_MspInit 0 */

    __HAL_RCC_USART2_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /* 引脚复用：PA2 对应 USART2_TX，PA3 对应 USART2_RX。 */
    GPIO_InitStruct.Pin = GPIO_PIN_2;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_3;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    HAL_NVIC_SetPriority(USART2_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
    /* USER CODE BEGIN USART2_MspInit 1 */
    /* USER CODE END USART2_MspInit 1 */
  }

}

/* 用途待核实。对应外设的 HAL 反初始化路径会回调此处释放资源；正式 main 没有调用该反初始化流程。 */
void HAL_UART_MspDeInit(UART_HandleTypeDef* huart)
{
  if(huart->Instance==USART1)
  {
    /* USER CODE BEGIN USART1_MspDeInit 0 */
    /* USER CODE END USART1_MspDeInit 0 */

    __HAL_RCC_USART1_CLK_DISABLE();

    /* 引脚复用：PA9 对应 USART1_TX，PA10 对应 USART1_RX。 */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_9|GPIO_PIN_10);

    /* USER CODE BEGIN USART1_MspDeInit 1 */
    /* USER CODE END USART1_MspDeInit 1 */
  }
  else if(huart->Instance==USART2)
  {
    /* USER CODE BEGIN USART2_MspDeInit 0 */
    /* USER CODE END USART2_MspDeInit 0 */

    __HAL_RCC_USART2_CLK_DISABLE();

    /* 引脚复用：PA2 对应 USART2_TX，PA3 对应 USART2_RX。 */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_2|GPIO_PIN_3);

    HAL_NVIC_DisableIRQ(USART2_IRQn);
    /* USER CODE BEGIN USART2_MspDeInit 1 */
    /* USER CODE END USART2_MspDeInit 1 */
  }

}

/* USER CODE BEGIN 1 */
/* USER CODE END 1 */
