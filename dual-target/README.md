# STM32 开发板与裸芯双目标

**当前实施目标采用 STM32F103C8T6 裸芯。** 按 [裸芯最小系统台架](裸芯最小系统台架.md) 接线，使用 [裸芯固件](build/bare-f103c8/bare-f103c8.hex)。开发板构建作为历史对照。

如果从零搭建，先读 [从零完成二维滚球板课设](从零完成二维滚球板课设.md)，按阶段保留自己的测量、验收与排错记录。

两版使用同一份 SeniorX52 应用源码，分别按 STM32F103RBT6 的 128 KiB Flash 和 STM32F103C8T6 的 64 KiB Flash 链接。两版使用相同的 Cortex-M3 启动向量、20 KiB SRAM、原工程 64 MHz HSI/PLL 配置和串口协议。代码未改动，当前产物用于台架基线。

| 硬件 | 烧录接口 | PWM | 上位机 |
|---|---|---|---|
| NUCLEO-F103RB | Mini-USB 接板载 ST-LINK | A0/PA0 → X，A1/PA1 → Y | 默认板载虚拟 COM 接 USART2，921600 8N1 |
| STM32F103C8T6 裸芯最小系统 | 外接 SWD，接 SWDIO/PA13、SWCLK/PA14、NRST、GND 和目标电压参考 | PA0 → X，PA1 → Y | 外接 3.3 V USB-UART，适配器 TX→PA3，RX←PA2，共地 |

裸芯需要一块已装配的最小系统板或焊接转接板。按 LQFP48 针脚图连接所有供电和地，布置 3.3 V 稳压、VDD/VDDA 去耦、VBAT、BOOT0 默认低和 NRST。原固件使用内部 HSI，首轮可以沿用。舵机独立供电并与逻辑共地。 [STM32F103 数据手册](https://www.st.com/resource/en/datasheet/stm32f103r8.pdf) · [ST AN2586 最小系统参考](https://www.st.com/resource/en/application_note/an2586-getting-started-with-stm32f10xxx-hardware-development-stmicroelectronics.pdf) · [Nucleo 用户手册](https://www.st.com/resource/en/user_manual/um1724-.pdf)

先用 SWD 连接并核对目标芯片，再烧录对应 HEX。两版使用同一组验收步骤：

1. 舵机断开，测 PA0/PA1 的 20 ms PWM 周期及启动中位脉宽。
2. 发送原协议的手动模式包，核对 JSON 响应和两路 PWM 是否各自变化。若 921600 不稳定，统一调整上位机与 MCU 后重测。
3. 接一只舵机校方向、零位和限位，再上双轴机构。同一套摄像头和机架可以在两块主控间切换，便于对比。
4. 带球前完成断链回平。原版的安全模式处理为空，台架基线不具备这一保护，实际带载固件需补齐后再进行定点、圆与 8 字验收。

可以用 `python dual-target/build.py <Arm GNU Toolchain 的 bin 路径>` 重建，默认输出到 `dual-target/build/`。
