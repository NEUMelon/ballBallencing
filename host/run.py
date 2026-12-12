"""上位机入口。正式网页版使用 python host/run.py --web。"""

import argparse
from pathlib import Path
import sys

import routes


ROOT = Path(__file__).resolve().parent

# 桌面、网页和演示控制器共用的当前模式与手绘笔迹。
STAGE = "point"
STROKE = None


def main():
    """加载 B 版控制器，建立演示会话，然后启动界面。"""
    args = parse_args()
    controller_module = load_controller(ROOT)
    if args.check:
        print("OK", controller_module.DEMO_VARIANT, controller_module.__file__)
        return

    from bench_demo import create_bench_demo
    from bridge import attach

    output = ROOT / "results"
    output.mkdir(exist_ok=True)

    # BenchDemo 加入演示流程。每帧的视觉、测速和串口发送仍由 B 版 Demo 处理。
    scope = globals()
    bench_class = create_bench_demo(controller_module, args, output, scope)
    controller_module.cv2.setLogLevel(0)
    window = controller_module.tk.Tk()
    if not args.web:
        attach(controller_module, bench_class, window, scope)
        window.mainloop()
        return

    # 网页版沿用同一个控制器和 Tk 事件循环，只在浏览器里显示控制台。
    from web_console import WebConsole

    window.withdraw()
    web = WebConsole()
    try:
        app = attach(controller_module, bench_class, window, scope)
        app.web_console = web
        web.start(app, controller_module, scope)
        window.mainloop()
    finally:
        web.close()


def parse_args():
    """读取界面选项和检查开关，控球版本固定为 B-precise。"""
    parser = argparse.ArgumentParser(description="启动 STM32 球台演示")
    interface = parser.add_mutually_exclusive_group()
    interface.add_argument("--web", action="store_true", help="打开网页版控制台")
    interface.add_argument("--defense", action="store_true", help="打开桌面答辩控制台")
    parser.add_argument("--check", action="store_true", help="检查控制器能否加载")

    # 兼容以前的 B --precise --draw-once 启动命令。
    parser.add_argument("version", nargs="?", choices=("B",), type=str.upper, help=argparse.SUPPRESS)
    parser.add_argument("--precise", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--draw-once", action="store_true", help=argparse.SUPPRESS)

    args = parser.parse_args()
    # 网页复用桌面答辩面板的点选、调参和标定操作。
    if args.web:
        args.defense = True
    return args


def load_controller(root):
    """加载正式 B 版和本机的四角标定、水平舵角。"""
    sys.path[:0] = [str(root / "B"), str(root / "shared")]
    import seniorx52_demo as controller_module

    setup = routes.config("point-calibration")
    controller_module.PREVIEW_CORNERS = controller_module.np.float32(setup["corners_normalized"])
    controller_module.DEFAULT_LEVEL = tuple(setup["level"])
    return controller_module


if __name__ == "__main__":
    main()
