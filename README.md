# STM32 二维视觉滚球板

微机原理课程设计。上位机用 USB 摄像头识别球心，生成点选、圆、八字或手绘参考轨迹，通过 CH340 将控制所需的数据发给 STM32F103C8T6。单片机用 USART2 中断接收数据，执行双轴 PID，由 TIM2 输出两路 PWM，带动舵机和连杆控制台板倾斜。

**准备答辩请先读[从上电到两路舵机](firmware/固件中文阅读版.md)。本分支是寄存器版固件提交候选，已完成离线对照，真板复测待做。**

## 从哪里开始

| 目录 | 放了什么 |
| --- | --- |
| [`host/`](host/) | 正式 B-precise 上位机，含网页版、桌面版、视觉、路线生成、串口协议、离线测试及评分。`A`、`C` 是早期对照。 |
| [`firmware/`](firmware/) | 寄存器版候选的 STM32 源码、构建脚本及原实机正式版的 C8T6 HEX。 |
| [`hardware/`](hardware/) | 嘉立创 EDA 四孔接口板与 Gerber、KiCad 工程、机构与相机支架的打印件、可编辑模型及来源。 |
| [`experiments/`](experiments/) | 早期上位机与 STM32 SRAM 迁移试验，含控制内核、板端工程、回放和联调脚本。 |
| [`data/`](data/) | 点选、四项联测和 SRAM 试验的数值轨迹，以及调参和验证记录。 |
| [`docs/`](docs/) | 从界面到 PWM 的源码地图、接线入口和原工作区索引。 |
| [`reference/`](reference/) | SeniorX52 原 Java / Python 上位机参考源码。 |

## 运行正式演示

上位机使用 Windows 和 Python 3.9–3.12，需要 Tkinter、USB 摄像头和 CH340。下面的命令从仓库根目录运行。

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe host\run.py B --precise --draw-once --web --check
.\.venv\Scripts\python.exe host\run.py B --precise --draw-once --web
```

`--check` 只做导入检查。网页版在启动电脑的本地浏览器打开。用 `--defense` 替换 `--web` 可打开桌面答辩界面。省略这两个参数可打开带 F7 点选、F6 接圆或自动联测的窗口。

首次运行先核对镜头与板面四角，空台确认水平舵角、通信和动作方向，再启动带球控制。随仓附带的 [标定示例](host/point-calibration.example.json) 来自项目台架。标定和水平角更新保存在本机 `host/point-calibration.json`，新采集数据保存在 `host/results/`。 [接线和源码地图](docs/PROJECT_MAP.md)

## 离线验证

```powershell
.\.venv\Scripts\python.exe host\test_draw.py
.\.venv\Scripts\python.exe host\score_circle.py data\demo\draw-4c468ea9-take.json
```

第一条用近似动力学和模拟设备检查控制链。第二条从真实轨迹重算走圆指标。固件构建和 SRAM 实验的工具要求见各自说明。 [固件](firmware/README.md) · [迁移试验](experiments/README.md) · [数据说明](data/README.md)

## 来源

STM32 固件及参考上位机基于 [SeniorX52 的 MIT 工程](https://github.com/SeniorX52/Vision-Guided-Ball-Balancing-2DOF)。机构与相机支架的部分设计基于 [HanRabbit/FlexBall](https://github.com/HanRabbit/FlexBall)，相应目录保留 GPL 许可。第三方库的许可保存在各自源码目录。课设工作包括机械装配、接口板、现场标定与实测，以及针对这台装置的视觉识别、上位机跟踪、演示控制台和板端迁移实验。 [源码与贡献](docs/PROJECT_MAP.md)
