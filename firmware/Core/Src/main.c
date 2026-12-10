/* USER CODE BEGIN Header */
/* 程序入口、串口接收与模式分发。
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
#include "servo.h"
#include "data_handler.h"
#include "control.h"
/* USER CODE END Includes */

/* USER CODE BEGIN PTD */
/* USER CODE END PTD */

/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* USER CODE BEGIN PM */
/* USER CODE END PM */


TIM_HandleTypeDef htim1;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
/* USER CODE END PV */

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
/* USER CODE END PFP */

/* USER CODE BEGIN 0 */
/* USART2 一次只收一个字节，同一帧要经历 100 次接收完成回调。
 * 搜索帧头时 prev_byte 记住前一字节，用来跨回调识别 AA 55。
 * 同步后 sync_found 保持为真，rx_index 指向下一次交给 HAL 的写入槽；
 * rx_buffer 保存已收部分，直到能够校验完整的 97 字节载荷。 */
static uint8_t rx_buffer[PACKET_SIZE + 3];
static uint16_t rx_index = 0;
/* 跨回调的解析状态：false 扫描帧头，true 按固定帧长接收。 */
static bool sync_found = false;
static uint8_t prev_byte = 0;
/* 中断逐字段写入最近的有效载荷，主循环反复读取同一对象。
 * 这里没有队列、双缓冲或读侧临界区，一轮控制跨多次读取时可能遇到新帧。 */
DataHandler dataHandler;
/* USER CODE END 0 */

/* 正式演示使用。Reset_Handler 完成 C 运行时初始化后进入 main。
 * 先配置时钟、GPIO、TIM1、USART2，挂接首字节接收，再启动舵机 TIM2、等待 1 s。
 * 最后初始化共享 dataHandler 与控制器；进入 while(1) 后每轮按当前模式分发。 */
int main(void)
{

  /* USER CODE BEGIN 1 */
  /* USER CODE END 1 */

  /* 初始化底层硬件与系统节拍，后面的毫秒延时由此计时。 */
  HAL_Init();

  /* USER CODE BEGIN Init */
  /* USER CODE END Init */

  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* USER CODE END SysInit */

  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_USART2_UART_Init();

  /* USER CODE BEGIN 2 */
  /* USER CODE END 2 */

  /* USER CODE BEGIN WHILE */
  /* 登记接收地址和长度并开启接收中断，main 随即往下走。下一字节由 USART2_IRQHandler 接手。
   * 启动等待期间到达的帧可能被稍后的 DataHandler_Init 清掉。 */
  HAL_UART_Receive_IT(&huart2, &rx_buffer[rx_index], 1);
  Servo_Init();
  HAL_Delay(1000);
  DataHandler_Init(&dataHandler);
  Control_init(&dataHandler);

  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    updateController_noUpdate();
  }
  /* USER CODE END 3 */
}

/* 正式演示使用。main 配置 HSI 8 MHz ÷ 2 × 16 得到 64 MHz 系统时钟。
 * APB1 二分频后为 32 MHz，TIM2 时钟倍频回 64 MHz，供 Servo_Init 设置周期。 */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL16;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /* 设置内核和外设总线分频。 */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN I2C2_Init 0 */
/* USER CODE END I2C2_Init 0 */
/* USER CODE BEGIN I2C2_Init 1 */
/* USER CODE END I2C2_Init 1 */
/* USER CODE BEGIN I2C2_Init 2 */
/* USER CODE END I2C2_Init 2 */

/* 正式演示使用（启动配置）。main 初始化 TIM1 基本计数器；舵机的周期和比较值另在 servo.c 的 TIM2 中设置。 */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */
  /* USER CODE END TIM1_Init 0 */

  TIM_SlaveConfigTypeDef sSlaveConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */
  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sSlaveConfig.SlaveMode = TIM_SLAVEMODE_DISABLE;
  sSlaveConfig.InputTrigger = TIM_TS_ITR0;
  if (HAL_TIM_SlaveConfigSynchro(&htim1, &sSlaveConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */
  /* USER CODE END TIM1_Init 2 */

}

/* USER CODE BEGIN USART1_Init 0 */
/* USER CODE END USART1_Init 0 */
/* USER CODE BEGIN USART1_Init 1 */
/* USER CODE END USART1_Init 1 */
/* USER CODE BEGIN USART1_Init 2 */
/* USER CODE END USART1_Init 2 */

/* 正式演示使用。main 将 huart2 设为 921600 bit/s、8N1、收发双向；HAL_UART_Init 调用工程的 HAL_UART_MspInit 配置引脚和 NVIC。 */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */
  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */
  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 921600;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */
  /* USER CODE END USART2_Init 2 */

}

/* 正式演示使用。main 配置 PA0/PA1 为复用推挽输出，随后 TIM2 的 CH1/CH2 波形从这两个引脚送往舵机。 */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */
  /* USER CODE END MX_GPIO_Init_1 */

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* 正式演示使用。主循环每次迭代读取 dataHandler.operationMode。开机 IDLE 输出零指令；
 * 上位机 send_pose 发 MANUAL 直接设置两轴角度并回报，target_packet 发 AUTOMATIC，选择 PID 后执行 Control_Loop。
 * 同一帧可以被使用多次，因此主循环、图像帧率与 50 Hz PWM 是三种时序。 */
void updateController_noUpdate(void) {
    switch (dataHandler.operationMode) {
        case MODE_IDLE:
            Servo_X_SetAngle(0);
            Servo_Y_SetAngle(0);
            Control_Reset();
            break;
        case MODE_MANUAL: {
            /* 上位机应用水平角时直接指定两轴指令角，清掉上次自动控制的历史输出。 */
            Control_Reset();
            Servo_X_SetAngle(dataHandler.manualAngleX);
            Servo_Y_SetAngle(dataHandler.manualAngleY);
            char reply[255];
            snprintf(reply, sizeof(reply),
                     "{\"Servo_X\":%.2f,\"Servo_Y\":%.2f,\"desired_X\":%.2f,\"desired_Y\":%.2f}",
                     dataHandler.manualAngleX, dataHandler.manualAngleY, 0.0, 0.0);
            UART_sendString(reply);
            UART_sendString("\r\n");
            break;
        }
        case MODE_AUTOMATIC:
            /* 四种界面任务都由电脑给出当前目标，两项选择器在线上均为零。 */
            if (dataHandler.controlMode == MODE_PID && dataHandler.trajectoryMode == MODE_POINT) {
                Control_Loop();
            }
            break;
        default:
            break;
    }
}

/* 正式演示使用。USART2_IRQHandler 经 HAL_UART_IRQHandler 在中断上下文调用此回调；
 * HAL 已将一个字节放进上次登记的槽。识别连续 AA 55 后，每次回调推进 rx_index。
 * 收到第 100 字节时比较 XOR，通过才把载荷交给 DataHandler_ProcessUARTData。
 * 完整帧处理后重新搜索帧头；每次 USART2 字节回调末尾都要挂接下一字节。 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART2) {
        uint8_t current_byte = rx_buffer[rx_index];
        if (!sync_found) {
            if (prev_byte == START_BYTE_1 && current_byte == START_BYTE_2) {
                sync_found = true;
                rx_index = 0;
                rx_buffer[rx_index++] = prev_byte;
                rx_buffer[rx_index++] = current_byte;
            }
            prev_byte = current_byte;
        }
        else {
            if (rx_index < sizeof(rx_buffer)) {
                rx_buffer[rx_index++] = current_byte;
            }

            if (rx_index == sizeof(rx_buffer)) {
                /* [0..1] 帧头，[2..98] 载荷，[99] 校验。校验失败保留 dataHandler 旧值。 */
                uint8_t checksum = 0;
                for (uint16_t i = 2; i < PACKET_SIZE + 2; i++) {
                    checksum ^= rx_buffer[i];
                }

                if (checksum == rx_buffer[PACKET_SIZE + 2]) {
                    DataHandler_ProcessUARTData(&dataHandler, rx_buffer + 2, PACKET_SIZE);
                }
                sync_found = false;
                rx_index = 0;
            }
        }
        HAL_UART_Receive_IT(huart, &rx_buffer[rx_index], 1);
    }
}

/* 正式演示使用。Control_Loop 和 MANUAL 分支将 JSON 与换行经 huart2 阻塞发回上位机。回报角度取自软件计算或请求值。 */
void UART_sendString(char *str) {
    HAL_UART_Transmit(&huart2, (uint8_t *)str, strlen(str), HAL_MAX_DELAY);
}

/* USER CODE END 4 */

/* 正式演示使用（初始化失败路径）。时钟或外设配置失败时进入，关中断并停在循环中。 */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */

  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT

/* 用途待核实。仅 USE_FULL_ASSERT 启用时由 HAL 断言调用，参数为源文件和行号；本实现未输出诊断。 */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* USER CODE END 6 */
}
#endif
