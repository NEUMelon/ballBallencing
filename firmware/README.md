# 正式演示固件

`Core/` 保留正式演示使用的 SeniorX52 STM32 控制实现。`Drivers/` 和 `Middlewares/` 包含构建所需的 CMSIS、HAL 和 FreeRTOS 及相应许可证。`objects.list` 来自原 CubeIDE 工程的编译清单。

使用带 Newlib Nano 的完整 Arm GNU Toolchain。从仓库根目录运行以下命令，将参数替换为工具链的 `bin` 目录。

```powershell
python firmware/build.py 'C:\toolchains\arm-gnu\bin'
```

输出位于 `firmware/build/`，包括 64 KiB Flash 的 `bare-f103c8` 和 128 KiB 的 `nucleo-f103rb`。实机用的是 C8T6 版本。仓库提供实验台历史烧录与回读一致的 [`bare-f103c8.hex`](releases/bare-f103c8.hex)，SHA-256 为 `601c9ed38054577e1dccd76fef44951836a8d958643ac419d191ad6ba27d51fb`。软件重建产物可能因工具链和路径变化而不同。

入口为 [`main.c`](Core/Src/main.c)。USART2 使用 PA2 TX、PA3 RX，921600 8N1。PA0 / PA1 分别输出 X / Y 舵机 PWM，周期约 20 ms。通过 ST-LINK / SWD 调试或烧录；正式演示运行时走 CH340 串口。 [代码地图](../docs/PROJECT_MAP.md)
