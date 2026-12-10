/* USER CODE BEGIN Header */
/* 程序入口。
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

#include "board.h"
#include "control.h"
#include "data_handler.h"
#include "servo.h"

/* 中断负责收字节。主循环每转一轮，取出最近一帧有效指令并更新两轴。 */
int main(void) {
    Board_InitClock();
    Board_InitPins();
    Board_InitUart();
    Servo_Init();

    Board_WaitStartup();       /* 保留演示固件上电后约一秒的准备时间。 */
    Protocol_ResetCommand();   /* 准备期间可能收到数据，从待机开始。 */
    Control_Init();

    while (1) {
        Control_Step();
    }
}
