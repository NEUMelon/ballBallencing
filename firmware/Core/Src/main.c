/* USER CODE BEGIN Header */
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
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "servo.h"
#include "data_handler.h"
#include "MPU6050.h"
#include "control.h"
#include "math.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c2;

TIM_HandleTypeDef htim1;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C2_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#define RX_BUFFER_SIZE  256
/* USART2 一次只收一个字节，同一帧要经历 100 次接收完成回调。
 * 搜索帧头时 prev_byte 记住前一字节，用来跨回调识别 AA 55。
 * 同步后 sync_found 保持为真，rx_index 指向下一次交给 HAL 的写入槽；
 * rx_buffer 保存已收部分，直到能够校验完整的 97 字节载荷。 */
static uint8_t rx_buffer[PACKET_SIZE + 3];  // Data + 2 start bytes + 1 checksum
static uint16_t rx_index = 0;
/* 跨回调的解析状态：false 扫描帧头，true 按固定帧长接收。 */
static bool sync_found = false;
static uint8_t prev_byte = 0;
HAL_StatusTypeDef status;
/* 中断逐字段写入最近的有效载荷，主循环反复读取同一对象。
 * 这里没有队列、双缓冲或读侧临界区，一轮控制跨多次读取时可能遇到新帧。 */
DataHandler dataHandler;
MPU6050_HandleTypeDef mpu;
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
/* 正式演示使用。Reset_Handler 完成 C 运行时初始化后进入 main。
 * 先配置时钟、GPIO、TIM1、USART2，挂接首字节接收，再启动舵机 TIM2、等待 1 s。
 * 最后初始化共享 dataHandler 与控制器；进入 while(1) 后每轮按当前模式分发。 */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_USART2_UART_Init();
  //MX_I2C2_Init();
  //MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  /* 登记接收地址和长度并开启接收中断，main 随即往下走。下一字节由 USART2_IRQHandler 接手。
   * 启动等待期间到达的帧可能被稍后的 DataHandler_Init/Reset 清掉。 */
  status = HAL_UART_Receive_IT(&huart2, &rx_buffer[rx_index], 1);
  Servo_Init();
  HAL_Delay(1000);
  DataHandler_Init(&dataHandler);
  DataHandler_Reset(&dataHandler);
  Control_init(&dataHandler);
  //initHC();
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  updateController_noUpdate();
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
/* 正式演示使用。main 配置 HSI 8 MHz ÷ 2 × 16 得到 64 MHz 系统时钟。
 * APB1 二分频后为 32 MHz，TIM2 时钟倍频回 64 MHz，供 Servo_Init 设置周期。 */
void SystemClock_Config(void)
{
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
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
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

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
/* 其他模式使用（IMU 配套）。启用时通过 HAL 初始化 I2C2，供 MPU6050 读写；正式 main 未调用。 */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 100000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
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

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
/* 其他模式使用（蓝牙配置配套）。若启用则配置 huart1，供 HC05_SendCommand 回显；正式 main 未调用。 */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 9600;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
/* 正式演示使用。main 将 huart2 设为 921600 bit/s、8N1、收发双向；HAL_UART_Init 调用工程的 HAL_UART_MspInit 配置引脚和 NVIC。 */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate =921600;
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

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
/* 正式演示使用。main 配置 PA0/PA1 为复用推挽输出，随后 TIM2 的 CH1/CH2 波形从这两个引脚送往舵机。 */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */
  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);

  /*Configure GPIO pins : PA0 PA1 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PB0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
char rx_buffer2[128];

/* 其他模式使用。initHC 配置 HC-05 时调用；通过指定串口发 AT 命令，将应答存入 rx_buffer2，再经 USART1 回显。 */
void HC05_SendCommand(UART_HandleTypeDef *hc05_uart, const char *cmd) {
    HAL_UART_Transmit(hc05_uart, (uint8_t*)cmd, strlen(cmd), HAL_MAX_DELAY);
    memset(rx_buffer2, 0, sizeof(rx_buffer2));
    HAL_UART_Receive(hc05_uart, (uint8_t*)rx_buffer2, sizeof(rx_buffer2)-1, 200);
    HAL_UART_Transmit(&huart1, (uint8_t*)"\r\nHC-05> ", 8, HAL_MAX_DELAY);
    HAL_UART_Transmit(&huart1, (uint8_t*)cmd, strlen(cmd), HAL_MAX_DELAY);
    HAL_UART_Transmit(&huart1, (uint8_t*)"\r\nResponse> ", 12, HAL_MAX_DELAY);
    HAL_UART_Transmit(&huart1, (uint8_t*)rx_buffer2, strlen(rx_buffer2), HAL_MAX_DELAY);
    HAL_Delay(100);
}

/* 其他模式使用。蓝牙配置入口，改写 huart2 的波特率并调用 HC05_SendCommand；正式 main 的调用已注释。 */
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
/* 用途待核实。此入口按 newDataAvailable 消费更新，清标志再进入分发函数。正式 while(1) 直接调用下一个函数。 */
void updateController(void) {

	static DataHandler* handler = &dataHandler;
    if (DataHandler_IsNewDataAvailable(handler)) {
        DataHandler_ClearNewDataFlag(handler);
        updateController_noUpdate();
    }
}
/* 正式演示使用。主循环每转一轮读取 dataHandler.operationMode。开机 IDLE 输出零指令；
 * 上位机 send_pose 发 MANUAL 直接设置两轴角度并回报，target_packet 发 AUTOMATIC 进入内层分发。
 * 同一帧可以被使用多次，因此主循环、图像帧率与 50 Hz PWM 是三种时序。 */
void updateController_noUpdate(void){
			static DataHandler* handler = &dataHandler;
	        switch(DataHandler_GetOperationMode(handler)) {
	            case MODE_IDLE:
	            	Servo_X_SetAngle(0);
	            	Servo_Y_SetAngle(0);
	            	Control_Reset();

	            	break;
	            /* 其他模式使用。板端校准可试角、存入 RAM 或重置零位；正式上位机应用水平角走 MANUAL。 */
	            case MODE_CALIBRATION:
	            	Control_Reset();
	            	switch(DataHandler_GetCalibrationMode(handler)){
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
                    /* 正式 target_packet 仅将 operationMode 置 3，trajectoryMode 保持 0（POINT）。
                     * 定点和走圆都进入 Control_Loop；CIRCLE、INFINITY、PATH 为其他协议选项。 */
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
	            	        	//Control_Loop();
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
	            	         handler->manualAngleX, handler->manualAngleY,0.0f,0.0f);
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
/* 用途待核实。MODE_SAFE 先 Control_Reset 再到此处；当前函数体为空，没有向 TIM2 写入新的回平命令。 */
void safeShutdownProcedure(void){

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

/* 用途待核实。供 UART_sendNumber 输出单字符；正常控制回复走 UART_sendString。 */
void UART_send_Char(char data) {
    HAL_UART_Transmit(&huart2, (uint8_t*)&data, 1, HAL_MAX_DELAY);
}
/* 用途待核实。轮询接收指定字节数到调用者缓冲区，超时 1000 ms；正式收包走单字节中断。 */
void UART_receive_Data(char* data,uint16_t size)
{
    HAL_UART_Receive(&huart2, (uint8_t*)data, size, 1000);
}

/* 用途待核实。发送以零结尾的文本，超时 1000 ms；未见正式控制入口调用。 */
void UART_send_Data(char* data)
{
    HAL_UART_Transmit(&huart2, (uint8_t*)data, strlen(data), 1000);
}
/* 用途待核实。将整数拆成十进制字符交给 UART_send_Char，未见正式回报路径调用。 */
void UART_sendNumber(int32_t TxNumber) {
    if (TxNumber == 0) {
        UART_send_Char('0');
        return;
    }

    char buffer[12];
    int index = 0;
    if (TxNumber < 0) {
        UART_send_Char('-');
        TxNumber = -TxNumber;
    }
    while (TxNumber != 0) {
        buffer[index++] = (TxNumber % 10) + '0';
        TxNumber /= 10;
    }
    for (int i = index - 1; i >= 0; i--) {
        UART_send_Char(buffer[i]);
    }
}
/* 用途待核实。按调试文本输出三个增益，调用 DataHandler_GetPID_* 和 UART_sendString；自动模式回报走 Control_Loop 的 JSON。 */
void SendPIDValues(DataHandler* handler) {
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


/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
/* 正式演示使用（初始化失败路径）。时钟或外设配置失败时进入，关中断并停在循环中。 */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
/* 用途待核实。仅 USE_FULL_ASSERT 启用时由 HAL 断言调用，参数为源文件和行号；本实现未输出诊断。 */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
