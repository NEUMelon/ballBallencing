# 控制实验与历史版本

- [`legacy-host/`](legacy-host/) 保存早期单项调试用的视觉串口控制台和台架辅助脚本。正式演示入口见仓库首页。
- [`mcu-control/`](mcu-control/) 将插值、估速、部分调速及纠偏迁入 STM32，含 Cortex-M3 指令回放、真实 SRAM 试验源码和离线检查。板端实验原始说明与实测文件另附。 [板端试验说明](mcu-control/board/真板试验说明.txt) · [实测数据](../data/mcu-control/)

在 Windows 上使用 ARM Compiler 6。安装 `requirements-experiments.txt`，把 `ARMCLANG_BIN` 指向编译器的 `bin`，把 `PYTHON_EXE` 指向装好依赖的 Python。以下是只使用计算机的验证入口。

```powershell
$env:ARMCLANG_BIN = 'C:\Keil_v5\ARM\ARMCLANG\bin'
$env:PYTHON_EXE = (Resolve-Path .venv\Scripts\python.exe).Path
experiments\mcu-control\verify.cmd
experiments\mcu-control\board\offline.cmd
```

`shadow.elf` 对应纯计算内核。`board/` 下的实验镜像使用 SRAM 链接地址，正式演示固件应使用 [`firmware/releases/`](../firmware/releases/)。
