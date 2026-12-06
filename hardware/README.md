# 台架、接口板和打印件

- [`pcb/jlc-eda/`](pcb/jlc-eda/) 是已下单打样的 R1-4H 四孔接口板工程和 Gerber。打开工程前可先读 [接口说明](pcb/jlc-eda/打开工程与接线说明.md)。
- [`pcb/kicad/`](pcb/kicad/) 包含原理图、PCB 及项目自带封装库。制造文件以所选工程修订为准。
- [`mechanical/platform/`](mechanical/platform/) 保存平台支撑和舵臂相关 STEP / STL。
- [`mechanical/camera-mount/`](mechanical/camera-mount/) 保存相机支架的 STEP / STL 和 CadQuery 源文件。FlexBall 相关许可随各目录保存。

USB 转串口的 TX 接 PA3、RX 接 PA2，逻辑和舵机电源共地。舵机信号为 X 接 PA0、Y 接 PA1。按接口板说明分开核对舵机电源与逻辑电源，再带球运行。
