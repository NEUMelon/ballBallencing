# 答辩源码地图

| 要讲的环节 | 主入口与数据流 |
| --- | --- |
| 控制台启动 | [`host/run.py`](../host/run.py) 的 `main()` 载入 B 版，通过 [`host/bench_demo.py`](../host/bench_demo.py) 创建 `BenchDemo`。[`host/web_console.py`](../host/web_console.py) 和 [`host/defense_ui.py`](../host/defense_ui.py) 提供网页和桌面界面。 |
| 视觉与速度 | [`host/B/seniorx52_demo.py`](../host/B/seniorx52_demo.py) 的 `Camera` 取图，`Demo.process()` 做四角透视校正，`track()` 找球，`estimate_point_velocity()` 用近期位置估计速度。 |
| 定点、圆、八字和手绘 | [`host/bridge.py`](../host/bridge.py) 接收模式和按键。`BenchDemo.aim()` 接收点选，[`host/routes.py`](../host/routes.py) 的 `build()`、[`host/eight_path.py`](../host/eight_path.py) 和 [`host/draw_path.py`](../host/draw_path.py) 生成各自的参考轨迹。 |
| 上位机控制与发帧 | `Demo.process()` 调 `target_packet()`，把球位、速度、水平角和纠偏量转换成报文。`Demo.send()` 经串口发出 `AA 55` 帧头、97 字节负载和 XOR 校验。 |
| STM32 收帧 | [`stm32f1xx_it.c`](../firmware/Core/Src/stm32f1xx_it.c) 的 `USART2_IRQHandler()` 交给 HAL，[`main.c`](../firmware/Core/Src/main.c) 的 `HAL_UART_RxCpltCallback()` 拼帧并校验，[`data_handler.c`](../firmware/Core/Src/data_handler.c) 写入数据结构。 |
| MCU 算舵角、定时器输出 | `updateController_noUpdate()` 调 [`control.c`](../firmware/Core/Src/control.c) 的 `Control_Loop()` 和 `Control_PID()`。[`servo.c`](../firmware/Core/Src/servo.c) 把舵角换成 TIM2 CH1 / CH2 的比较值，PA0 / PA1 输出 PWM。 |
| 闭环与验证 | 舵机改变板面倾角，相机下一帧重测球位。用 [`data/demo/`](../data/demo/) 对照同帧球位、准星与输出。板端迁移另见 [`experiments/mcu-control/`](../experiments/mcu-control/)。 |

正式演示的串口控球帧进入固件的 `MODE_AUTOMATIC → MODE_POINT → MODE_PID`。圆和八字的参考在电脑生成，逐帧送给固件。SeniorX52 提供已复现的 STM32 执行、接收协议和原上位机参考。课设在自建台架上实现和调试了白球识别、速度估计、分阶段路线、提前收力、操作界面和实机测量。源文件归属按各目录的来源和许可证追溯。

## 原工作区索引

| 原目录 | 整理后的入口 |
| --- | --- |
| `四项联测-1204`、`gemini` | [`host/`](../host/)，实际运行的前端和控制器放在一起。 |
| `Vision-Guided-Ball-Balancing-2DOF-main` | [`firmware/`](../firmware/) 与 [`reference/`](../reference/)。 |
| 早期 `dual-target`、`定点平衡测试包` 和各项复测包 | [`experiments/legacy-host/`](../experiments/legacy-host/) ，A、C 两套对照代码见历史提交 `a70393b`。 |
| `四项联测-1204/m3` | [`experiments/mcu-control/`](../experiments/mcu-control/)。 |
| `dual-target/接口板`、`dual-target/模型` | [`hardware/`](../hardware/)。 |
| 原 `ballBallencing-交接包` | 该仓库的历史提交 `570fc962`。 |
