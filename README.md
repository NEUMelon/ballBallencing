# STM32 二维视觉滚球板

本版采用 2026 年 12 月 12 日台架使用的 B-precise 网页控制台，配套 STM32F103C8T6 固件。四项功能为点选定点、圆周跟踪、八字跟踪和手绘轨迹跟踪。

## 运行

1. 在 Windows 上克隆仓库或解压下载的 ZIP。原演示电脑可双击 **启动网页控制台.cmd**，脚本优先使用已有的 Conda 环境 hello，找不到该环境时使用 PATH 中的 Python。
2. 其他电脑请使用带 Tkinter 的 Python 3.9 环境，先运行 `python -m pip install -r requirements.txt`。装好依赖后可离线运行。若只想核对导入和标定读取，运行 `python host/run.py --web --check`，该命令不连接硬件。
3. 连接外接相机和 CH340。程序自动查找唯一匹配的摄像头（0C45:6368）和串口模块（1A86:7523）。打开网页后确认相机和串口回传都在线。每次启动的本机端口可能不同。
4. 空台核对水平角和四角标定。首次启动使用[示例标定](host/point-calibration.example.json)，水平角为 X −28°、Y −18°。本机更新后，程序优先读取 `host/point-calibration.json`，该文件由 Git 忽略。更换机构或移动相机后需重新核对。点选模式先启动，再在框内选目标。手绘模式先画线，再启动。停止用页面按钮或 Esc，退出前收球并确认台面停稳。运行记录和导出的 CSV 保存在 `host/results/`。

## 代码入口

| 环节 | 文件与用途 |
| --- | --- |
| 启动与交互 | `host/run.py` 加载 B 版。`web_ui/` 和 `web_console.py` 提供本地网页。`defense_ui.py` 处理点选、手绘、标定和导出，`bridge.py` 检查启动条件并切换任务。 |
| 路线与反馈 | `host/routes.py`、`draw_path.py`、`eight_path.py` 生成参考轨迹。`bench_demo.py` 管理一次演示。`B/seniorx52_demo.py` 识别球心、估计速度并计算控制报文。 |
| 通信 | 自动跟踪使用 `target_packet()`，手动回平和舵角回读在 `host/shared/ball_control_trial.py`。串口为 921600、8N1，每帧含 AA 55 帧头、97 字节载荷和 1 字节异或校验。 |
| 下位机 | `firmware/Core/Src/main.c` 经 USART2 中断收帧，`data_handler.c` 解包，`control.c` 计算舵角，`servo.c` 经 TIM2 从 PA0、PA1 输出两路 PWM。 |

四种轨迹都在电脑上生成。自动帧经载荷偏移 4、8 传入参考位置，偏移 48、52 传入实测位置，固件走 MODE_AUTOMATIC → MODE_POINT → MODE_PID。偏移 40、44 只在手动模式传两轴舵角。原固件没有独立的断链回平逻辑，上位机发出回平请求后仍需串口链路可用。

## 构建与比对

已烧录相同版本的控制板无需重刷。核对过的文件为 `firmware/releases/bare-f103c8.hex`。重建时使用 Arm GNU Toolchain 13.3.Rel1（含 Newlib Nano），将下面的示例目录替换为工具链的 bin 目录。

```powershell
python firmware/build.py "C:\Toolchains\arm-gnu\bin"
```

输出在 `firmware/build/bare-f103c8/`。构建脚本自动核对 HEX 的 SHA-256，预期为 `601c9ed38054577e1dccd76fef44951836a8d958643ac419d191ad6ba27d51fb`。其他工具链版本可能产生不同文件。

- 上位机保留演示所用的 12 个 Python 文件、网页资源和配置。移出 A/C 试验版、离线评分、拟合和对比脚本、缓存及历史记录。保留桌面界面共用代码、启动检查、丢球保护和串口超时处理。
- 固件只构建 C8T6。依据链接映射移出 17 个编译单元、33 个未链接函数，按实际编译依赖保留头文件。保留 SysTick 依赖的 FreeRTOS 源码。未调用的蓝牙和 PID 打印辅助函数与运行代码共享只读数据，保留它们以维持原 HEX 布局。
- 离线对照使用相同的合成画面、模拟回传和网页指令。定点 205 帧、圆 501 帧、八字 428 帧、手绘 424 帧，另含丢球、回传超时和边界等检查，共 1600 帧逐字节相同。固件重编译结果与演示 HEX 一致。此对照未测量实机运动误差和延迟。

## 项目资料

[源码与接线](docs/PROJECT_MAP.md)　[接口板与机械设计](hardware/)　[实测数据](data/README.md)　[早期试验](experiments/README.md)　[上位机参考源码](reference/)

## 来源

STM32 固件及参考上位机基于 [SeniorX52 的 MIT 工程](https://github.com/SeniorX52/Vision-Guided-Ball-Balancing-2DOF)。机构与相机支架的部分设计基于 [HanRabbit/FlexBall](https://github.com/HanRabbit/FlexBall)，相应目录保留 GPL 许可。第三方库的许可保存在各自源码目录。课设工作包括机械装配、接口板、现场标定与实测，以及针对这台装置的视觉识别、上位机跟踪、演示控制台和板端迁移实验。 [源码与贡献](docs/PROJECT_MAP.md)

原项目的 MIT 许可见 [firmware/LICENSE](firmware/LICENSE) 和 [host/LICENSE-SeniorX52.txt](host/LICENSE-SeniorX52.txt)。
