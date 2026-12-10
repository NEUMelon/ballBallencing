# STM32 二维视觉滚球板固件 · 寄存器版提交候选

[从上电到 PWM 的中文导读](固件中文阅读版.md)按执行顺序链接到实际函数。应用代码集中在五个文件：程序入口 main.c、时钟和串口 board.c、协议 data_handler.c、控制 control.c、舵机 servo.c。寄存器名来自 ST 的 CMSIS 设备头文件，构建使用 ST 的启动汇编、向量表和系统初始化。HAL、FreeRTOS 和旧 CubeMX 工程配置保留作来源参考，均不参与本版的应用构建。

## 与演示版的关系

基线为[实机正式版 a70393b](https://github.com/NEUMelon/ballBallencing/tree/a70393b90957292ab41233115aec5ef82738bb2c/firmware)，提交历史包含 SeniorX52 固件和中文学习分支的整理，见[固件许可](LICENSE)。本分支重写外设驱动与收包方式，并整理控制计算，保留现有上位机的 100 字节帧格式、控制增益、水平角接口、舵角限幅和串口回报格式。手绘、八字和走圆继续由上位机给出随时间移动的目标。

本版从 USART2 中断直接读状态与数据寄存器。遇到线路错误时放弃部分帧、重新找帧头。每轮主循环使用一份完整指令。启动时先装载零指令对应的两路比较值，再开启 PWM。上电等待仍约一秒。此分支的寄存器配置和协议行为已在指令仿真中核对，板上启动瞬态、实际串口吞吐、舵机动作与球轨迹仍待实测。

## 编译与验证

从仓库根目录运行，参数换成本机 Arm GNU 工具链的 bin 目录。

~~~powershell
python firmware/build.py 'C:\toolchains\arm-gnu\bin'
~~~

C8T6 对应 firmware/build/bare-f103c8/，RB 对应 firmware/build/nucleo-f103rb/。两个目标均已通过 Arm GNU Toolchain 13.3.Rel1 编译和链接。仓库 [releases/bare-f103c8.hex](releases/bare-f103c8.hex) 是现场使用过的正式版文件。

用 [Cortex-M3 回放脚本](tests/replay_control.py) 做软件对照。需要 Python 包 unicorn 2.1 和 pyelftools 0.32，以及分别从正式版和本版构建的 C8 ELF。

~~~powershell
python firmware/tests/replay_control.py <正式版C8的ELF路径> <本版C8的ELF路径>
~~~

脚本从两份 ELF 的复位向量开始执行，在仿真外设上检查时钟、GPIO、串口和两路 PWM 的启动配置。输入覆盖待机、手动回平和限幅、自动双轴调节、球位失效、噪声、半帧、坏校验和连续 AA 包头。在 153 次主循环中逐次比较两路 CCR 和串口发送的每个字节，全部相同。另向本版单独注入四类接收错误，均在下一条有效帧恢复。
