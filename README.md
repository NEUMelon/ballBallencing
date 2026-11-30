# 板球平衡项目交接包

这份包用于组内继续调试 SeniorX52 风格的板球平衡项目。

当前运行入口是 `dual-target/seniorx52_demo.py`。电脑负责摄像头、白色乒乓球识别、四角显示和目标选择。STM32 自动模式负责根据当前位置、速度和目标计算两路舵机角度，再用 PA0、PA1 输出 PWM。

## 先看什么

1. 阅读 `01_当前状态与下一步任务.md`，了解目前已经完成的事情和还没有完成的事情。
2. 阅读 `02_组员运行说明.md`，按步骤启动程序。
3. 阅读 `接线与操作/板球平衡装置入门与接线手册-摄像头更新.docx`，按照片接线。
4. 需要研究参考工程时，阅读 `Vision-Guided-Ball-Balancing-2DOF-main/README.md`，再看 `gui/scripts/ball_tracker2.py`、`gui/.../MainPage.java`、`firmware/Core/Src/control.c` 和 `firmware/Core/Src/main.c`。

## 运行入口

```bat
C:\Users\DELL\.conda\envs\hello\python.exe dual-target\seniorx52_demo.py
```

程序启动后先显示全景画面。四角、摄像头方向和白球识别确认后，才点击“启动自动控制”。程序启动时不会自动推动舵机。

## 当前水平角

本轮现场确认的手动水平角是 `X = -16.5°`、`Y = -13.5°`。它是当前机械装配下的起点，不代表所有装配状态都适用。

## 文件范围

包内只放代码、文档、工程和实验数据。没有放组员人脸照片，也没有把摄像头现场照片作为运行依赖。
