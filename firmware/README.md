# STM32 固件中文学习版

**今晚从[一帧数据怎样变成两路舵机脉冲](固件中文阅读版.md)开始。** 前面一张表能串起全程。后面按执行顺序摘出当前分支的函数体，可以一边读中文说明，一边跳回对应的源码行。

## 源码阅读顺序

| 顺序 | 读哪个函数 | 读懂什么 |
| --- | --- | --- |
| 1 | [main](Core/Src/main.c#L64) → [MX_USART2_UART_Init](Core/Src/main.c#L194) | 上电初始化，USART2 设为 921600 bit/s、8N1。第一次调用 `HAL_UART_Receive_IT(..., 1)` 登记单字节接收。 |
| 2 | [USART2_IRQHandler](Core/Src/stm32f1xx_it.c#L134) → [HAL_UART_RxCpltCallback](Core/Src/main.c#L285) | 串口中断交给 HAL 读取字节，回调在多次中断之间记住进度。收齐后检查校验，末尾再次登记接收。 |
| 3 | [DataHandler_ProcessUARTData](Core/Src/data_handler.c#L44) → [parseDataPacket](Core/Src/data_handler.c#L20) | 线上帧为 2 字节帧头、97 字节载荷、1 字节异或校验。按固定偏移解出本帧控制需要的字段。 |
| 4 | [updateController_noUpdate](Core/Src/main.c#L250) → [Control_Loop](Core/Src/control.c#L119) → [Control_PID](Core/Src/control.c#L75) | 手动模式直接发舵角，自动模式逐轴使用位置误差与速度反馈，输出两轴舵机指令角。两轴各自保存积分和上次输出。 |
| 5 | [Servo_Init](Core/Src/servo.c#L11) → [Servo_X_SetAngle](Core/Src/servo.c#L38) / [Servo_Y_SetAngle](Core/Src/servo.c#L51) | 开机设定 TIM2 的周期。运行时把角度限幅、修正零位、换算为比较值。CH1/PA0 和 CH2/PA1 各输出一路 PWM，周期都是 20 ms。 |

老师若问“来了一个字节就算一次 PID 吗”，分三件事答。USART2 中断按字节接收。主循环反复使用最近的数据，一帧可以参与多次运算。TIM2 按自己的时钟输出脉冲。回报中的舵角来自软件，球有没有按预期移动，要看下一帧相机图像。

## 为什么这些代码可以删

上位机的 [target_packet](../host/B/seniorx52_demo.py#L559) 按同一个协议发送定点、走圆、八字和手绘的当前目标。四项任务在板端均选“自动、PID、点目标”。手动调平由 [send_pose](../host/shared/ball_control_trial.py#L39) 发送指定角度。

学习版删去了板端自行生成圆与八字、其他控制算法、旧校准模式与 Flash 存取、蓝牙、姿态传感器和调度器接口。板端仍接收完整的 100 字节帧，未使用的协议字段仍占原位置并参与校验。超出正式演示范围的旧模式可在[原版固件](https://github.com/NEUMelon/ballBallencing/tree/a70393b90957292ab41233115aec5ef82738bb2c/firmware)中查阅。原版基于 SeniorX52，许可见[固件许可](LICENSE)。

## 怎样验证这份学习版

使用 Arm GNU Toolchain 13.3.Rel1 为 STM32F103C8 和 STM32F103RB 编译并链接，两种目标均通过。随后在 Cortex-M3 指令仿真中，将相同的字节依次送入正式版和学习版的 USART2 中断入口，比较两路定时器比较值以及串口回报的每个字节。

输入包含 54 帧有效数据，以及帧头噪声和校验错误帧。还在一帧只收到一半时执行主循环，检查它继续使用上次有效数据。待机、手动回平、舵角限幅、自动双轴控制和球位无效等用例共执行 153 次主循环分发，两版输出逐次相同。这项验证覆盖软件行为，球台的实际运动效果仍以正式版实测为准。

从仓库根目录可重新编译学习版，参数填本机工具链的 bin 目录。

```powershell
python firmware/build.py 'C:\toolchains\arm-gnu\bin'
```

新产物在 `firmware/build/`。仓库里的[实机正式版 HEX](releases/bare-f103c8.hex)属于原版，SHA-256 为 `601c9ed38054577e1dccd76fef44951836a8d958643ac419d191ad6ba27d51fb`。
