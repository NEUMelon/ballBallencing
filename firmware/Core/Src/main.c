
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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

#include "main.h"

#include "servo.h"
#include "data_handler.h"
#include "control.h"
#include "math.h"

TIM_HandleTypeDef htim1;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART2_UART_Init(void);

static uint8_t rx_buffer[PACKET_SIZE + 3]; // Data + 2 start bytes + 1 checksum
static uint16_t rx_index = 0;
static bool sync_found = false;
static uint8_t prev_byte = 0;
HAL_StatusTypeDef status;
DataHandler dataHandler;

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void) {

    /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
    HAL_Init();

    /* Configure the system clock */
    SystemClock_Config();

    /* Initialize all configured peripherals */
    MX_GPIO_Init();
    MX_TIM1_Init();
    MX_USART2_UART_Init();

    // USART2 每次收 1 字节。后续接收由完成回调重新启动。

    status = HAL_UART_Receive_IT(&huart2, &rx_buffer[rx_index], 1);
    Servo_Init();
    HAL_Delay(1000);
    DataHandler_Init(&dataHandler);
    DataHandler_Reset(&dataHandler);
    Control_init(&dataHandler);
    while (1) {

        updateController_noUpdate();
    }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void) {
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
    RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL16;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    /** Initializes the CPU, AHB and APB buses clocks
  */
    RCC_ClkInitStruct.ClockType =
        RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) {
        Error_Handler();
    }
}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void) {

    TIM_SlaveConfigTypeDef sSlaveConfig = {0};
    TIM_MasterConfigTypeDef sMasterConfig = {0};

    htim1.Instance = TIM1;
    htim1.Init.Prescaler = 0;
    htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim1.Init.Period = 65535;
    htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 0;
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim1) != HAL_OK) {
        Error_Handler();
    }
    sSlaveConfig.SlaveMode = TIM_SLAVEMODE_DISABLE;
    sSlaveConfig.InputTrigger = TIM_TS_ITR0;
    if (HAL_TIM_SlaveConfigSynchro(&htim1, &sSlaveConfig) != HAL_OK) {
        Error_Handler();
    }
    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK) {
        Error_Handler();
    }
}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void) {

    huart2.Instance = USART2;
    huart2.Init.BaudRate = 921600;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart2) != HAL_OK) {
        Error_Handler();
    }
}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* GPIO Ports Clock Enable */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /*Configure GPIO pin Output Level */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);

    /*Configure GPIO pins : PA0 PA1 */
    GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /*Configure GPIO pin : PB0 */
    GPIO_InitStruct.Pin = GPIO_PIN_0;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

// 演示未调用此处的辅助函数。保留共用的只读字符串布局，以便逐字节核对演示 HEX。
char rx_buffer2[128];

void HC05_SendCommand(UART_HandleTypeDef *hc05_uart, const char *cmd) {
    HAL_UART_Transmit(hc05_uart, (uint8_t *)cmd, strlen(cmd), HAL_MAX_DELAY);
    memset(rx_buffer2, 0, sizeof(rx_buffer2));
    HAL_UART_Receive(hc05_uart, (uint8_t *)rx_buffer2, sizeof(rx_buffer2) - 1, 200);
    HAL_UART_Transmit(&huart1, (uint8_t *)"\r\nHC-05> ", 8, HAL_MAX_DELAY);
    HAL_UART_Transmit(&huart1, (uint8_t *)cmd, strlen(cmd), HAL_MAX_DELAY);
    HAL_UART_Transmit(&huart1, (uint8_t *)"\r\nResponse> ", 12, HAL_MAX_DELAY);
    HAL_UART_Transmit(&huart1, (uint8_t *)rx_buffer2, strlen(rx_buffer2), HAL_MAX_DELAY);
    HAL_Delay(100);
}

void initHC() {
    huart2.Init.BaudRate = 38400;
    HAL_UART_Init(&huart2);
    HAL_Delay(1000);
    HC05_SendCommand(&huart2, "AT\r\n");
    HC05_SendCommand(&huart2, "AT+UART=115200,1,0\r\n");
    HC05_SendCommand(&huart2, "AT+NAME=AVENGERS\r\n");
    HC05_SendCommand(&huart2, "AT+PSWD=1234\r\n");
    HC05_SendCommand(&huart2, "AT+ROLE=0\r\n");
    huart2.Init.BaudRate = 115200;
    HAL_UART_Init(&huart2);
    HC05_SendCommand(&huart2, "AT\r\n");
}

// 网页的四项跟踪任务共用自动模式的 MODE_POINT 分支，回平走手动模式。
void updateController_noUpdate(void) {
    static DataHandler *handler = &dataHandler;
    switch (DataHandler_GetOperationMode(handler)) {
    case MODE_IDLE:
        Servo_X_SetAngle(0);
        Servo_Y_SetAngle(0);
        Control_Reset();

        break;
    case MODE_CALIBRATION:
        Control_Reset();
        switch (DataHandler_GetCalibrationMode(handler)) {
        case MODE_IDLE_CALIB:
            Servo_X_Calib(DataHandler_GetCalibAngleX(handler));
            Servo_Y_Calib(DataHandler_GetCalibAngleY(handler));
            break;
        case MODE_SAVE:
            Servo_X_Save_Calib();
            Servo_Y_Save_Calib();
            break;
        case MODE_RESET:
            Servo_Reset_Calib();
            break;
        }
        break;

    case MODE_AUTOMATIC: {
        switch (handler->trajectoryMode) {
        case MODE_POINT:
            Control_Loop();
            break;

        case MODE_CIRCLE:
            generate_circle_points();
            break;

        case MODE_INFINITY:
            generate_infinity_points();
            break;
        case MODE_PATH:
            Control_Loop();
            break;
        default:
            break;
        }
        break;
    }

    case MODE_MANUAL:
        Control_Reset();
        Servo_X_SetAngle(DataHandler_GetManualAngleX(handler));
        Servo_Y_SetAngle(DataHandler_GetManualAngleY(handler));
        char debug_buf2[255];
        snprintf(debug_buf2, sizeof(debug_buf2),
                 "{\"Servo_X\":%.2f,\"Servo_Y\":%.2f,\"desired_X\":%.2f,\"desired_Y\":%.2f}",
                 handler->manualAngleX, handler->manualAngleY, 0.0f, 0.0f);
        UART_sendString(debug_buf2);
        UART_sendString("\r\n");
        memset(debug_buf2, 0, sizeof(debug_buf2));
        break;

    case MODE_SAFE:
        Control_Reset();

        safeShutdownProcedure();
        break;

    default:
        break;
    }
}

// 原固件的预留入口为空，断联判断和回平请求由上位机负责。
void safeShutdownProcedure(void) {}

// 帧头 AA 55，随后 97 字节载荷和 1 字节异或校验。只校验载荷。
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
        } else {
            if (rx_index < sizeof(rx_buffer)) {
                rx_buffer[rx_index++] = current_byte;
            }

            if (rx_index == sizeof(rx_buffer)) {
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

void UART_sendString(char *str) {
    HAL_UART_Transmit(&huart2, (uint8_t *)str, strlen(str), HAL_MAX_DELAY);
}

// 演示未调用此处的辅助函数。保留共用的只读字符串布局，以便逐字节核对演示 HEX。
void SendPIDValues(DataHandler *handler) {
    char buffer[32];
    snprintf(buffer, sizeof(buffer), "PID_KP: %.4f\r\n", DataHandler_GetPID_KP(handler));
    UART_sendString(buffer);
    memset(buffer, 0, sizeof(buffer));
    snprintf(buffer, sizeof(buffer), "PID_KI: %.4f\r\n", DataHandler_GetPID_KI(handler));
    UART_sendString(buffer);
    memset(buffer, 0, sizeof(buffer));
    snprintf(buffer, sizeof(buffer), "PID_KD: %.4f\r\n", DataHandler_GetPID_KD(handler));
    UART_sendString(buffer);
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void) {

    /* User can add his own implementation to report the HAL error return state */
    __disable_irq();
    while (1) {
    }
}

#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line) {

    /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
}
#endif /* USE_FULL_ASSERT */
