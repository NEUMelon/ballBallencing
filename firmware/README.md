# 正式演示固件

**[直接读带中文注释的固件主线](固件中文阅读版.md)**

## 中文导读 · 跟一帧数据读到舵机

学习分支以正式仓库的 [a70393b](https://github.com/NEUMelon/ballBallencing/commit/a70393b90957292ab41233115aec5ef82738bb2c) 为基线。先读第一列中的函数，遇到库调用时按需跟进去。第 1、2 步发生在上电时，第 3、4 步运行在接收中断里，第 5、6 步在主循环运行，第 7 步由定时器硬件持续输出。

| 阅读顺序与源码 | 读到这里要能回答的问题 |
| --- | --- |
| 1. [启动文件 · `Reset_Handler`](Core/Startup/startup_stm32f103c8tx.s#L61) → [main.c · `main`](Core/Src/main.c#L73) | 复位后先调用 `SystemInit`，复制已初始化数据，清零 BSS，再进入 C 运行时构造过程和 `main`。主程序初始化 HAL、系统时钟、GPIO、TIM1 和 USART2。 |
| 2. [main.c · 首次接收](Core/Src/main.c#L100) · [MSP · `HAL_UART_MspInit`](Core/Src/stm32f1xx_hal_msp.c#L139) · [servo.c · `Servo_Init`](Core/Src/servo.c#L19) | PA2 发、PA3 收，NVIC 放行 USART2 中断。在 `main` 中，`HAL_UART_Receive_IT(..., 1)` 登记一个字节的目的地址。随后 TIM2 启动 PWM，等待 1 s，初始化共享数据和控制器，再进主循环。 |
| 3. [stm32f1xx_it.c · `USART2_IRQHandler`](Core/Src/stm32f1xx_it.c#L144) → [HAL · `HAL_UART_IRQHandler`](Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_uart.c#L2350) → [main.c · `HAL_UART_RxCpltCallback`](Core/Src/main.c#L420) | RXNE 表示数据寄存器中有新字节。HAL 读 DR、写缓冲区；请求长度为 1，因此每收一字节就完成本次请求。回调末尾重新挂接下一字节。 |
| 4. [main.c · 接收状态](Core/Src/main.c#L54) → [data_handler.c · `DataHandler_ProcessUARTData` 和 `parseDataPacket`](Core/Src/data_handler.c#L22) · [字段定义](Core/Inc/data_handler.h#L50) | `prev_byte` 记前一字节，逐次识别 `AA 55`。`sync_found` 和 `rx_index` 记住是否已同步、下一字节写哪里。整帧共 100 字节，97 字节载荷的 XOR 与帧尾相符才解包到 `dataHandler`；失败则丢帧，继续找帧头。 |
| 5. [main.c · `updateController_noUpdate`](Core/Src/main.c#L336) ↔ [上位机 · `target_packet`](../host/B/seniorx52_demo.py#L641) | 正式定点、走圆均下发“自动 + PID + POINT”。走圆时上位机逐帧改变参考位置。待机回平另由 [`send_pose`](../host/shared/ball_control_trial.py) 发手动角度。 |
| 6. [control.c · `Control_Loop`](Core/Src/control.c#L324) → [`Control_update_parameters`](Core/Src/control.c#L397) → [`Control_PID`](Core/Src/control.c#L253) | 同一函数先算 X 再算 Y，两轴各保留积分和上次输出。包内位置用 cm、速度反馈用 cm/s、帧间隔用 s。正式帧令 Ki=0，位置项包含水平角与相对水平的驱动量，速度项提供阻尼，输出平滑后的两轴舵机指令角（°）。 |
| 7. [servo.c · `Servo_X_SetAngle`、`Servo_Y_SetAngle`](Core/Src/servo.c#L48) | 指令先限幅，再叠加各舵机自身的零位修正与 90° 中位量，换算成脉宽并写 CCR1/CCR2。TIM2 每计数 1 µs、每 20 ms 一周期，分别从 PA0/PA1 输出。 |

**答辩时分清三种时序。** 单字节接收完成时运行中断；主循环每转一轮便读取共享对象，没有等待新帧，也没有整帧读侧快照；TIM2 按自身时钟产生 PWM。自动模式串口回报中的 `Servo_X/Y` 是本轮计算的指令角。球的位置来自下一帧相机图像。

**选读其他代码。** 源内用“正式演示使用”“其他模式使用”“用途待核实”标记调用依据。`MODE_CIRCLE/INFINITY` 是可由协议选择的板内轨迹，和演示上位机的走圆入口分开。`MPU6050.c` 为可选姿态测量，`freertos.c` 为可选调度器接口；`sysmem_call.c` 保留旧版调度方案的出处，历史正文可在基线提交中查看。`syscalls.c`、`sysmem.c` 为 C 库提供底层接口，`system_stm32f1xx.c` 提供 CMSIS 系统初始化。首次阅读可以到第 7 步结束。

## 来源与构建

`Core/` 保留正式演示使用的 SeniorX52 STM32 控制实现。`Drivers/` 和 `Middlewares/` 包含构建所需的 CMSIS、HAL 和 FreeRTOS 及相应许可证。`objects.list` 来自原 CubeIDE 工程的编译清单。

使用带 Newlib Nano 的完整 Arm GNU Toolchain。从仓库根目录运行以下命令，将参数替换为工具链的 `bin` 目录。

```powershell
python firmware/build.py 'C:\toolchains\arm-gnu\bin'
```

输出位于 `firmware/build/`，包括 64 KiB Flash 的 `bare-f103c8` 和 128 KiB 的 `nucleo-f103rb`。实机用的是 C8T6 版本。仓库提供实验台历史烧录与回读一致的 [`bare-f103c8.hex`](releases/bare-f103c8.hex)，SHA-256 为 `601c9ed38054577e1dccd76fef44951836a8d958643ac419d191ad6ba27d51fb`。软件重建产物可能因工具链和路径变化而不同。

本次用 Arm GNU Toolchain 13.3.Rel1 分别构建正式基线与导读版。两个目标的 HEX 均与各自的基线逐字节一致；C8 的结果也与仓库提供的实机发行 HEX 一致。两版均报告相同的两个未使用函数警告（`MX_I2C2_Init`、`MX_USART1_UART_Init`）。此次验证为离线构建和文件比对。

入口为 [`main.c`](Core/Src/main.c)。USART2 使用 PA2 TX、PA3 RX，921600 8N1。PA0 / PA1 分别输出 X / Y 舵机 PWM，周期约 20 ms。通过 ST-LINK / SWD 调试或烧录；正式演示运行时走 CH340 串口。 [代码地图](../docs/PROJECT_MAP.md)
