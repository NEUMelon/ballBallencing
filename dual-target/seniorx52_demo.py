"""SeniorX52-style ball-plate demo using the existing STM32 PID firmware."""

import csv
from collections import deque
from functools import reduce
from operator import xor
from pathlib import Path
import struct
from threading import Event, Thread
from time import monotonic, sleep
import tkinter as tk
from tkinter import filedialog, ttk

import cv2
from cv2_enumerate_cameras import enumerate_cameras
import numpy as np
from PIL import Image, ImageTk
import serial
from serial.tools.list_ports import comports

from ball_control_trial import RESPONSE, read_pose, send_pose


BOARD = 300
CENTER = np.full(2, BOARD / 2, dtype=float)
DEFAULT_LEVEL = (-16.5, -13.5)
# Temporary starting corners from the current full-camera preview, in frame fractions.
PREVIEW_CORNERS = np.float32(((.201, .100), (.686, .057), (.708, .909), (.227, .940)))
CORNER_NAMES = ('左上', '右上', '右下', '左下')
BOARD_CORNERS = np.float32(((0, 0), (299, 0), (299, 299), (0, 299)))
# Project camera positions into the servo directions measured on the rig.
AXES = np.linalg.inv(RESPONSE)
AXES /= np.linalg.norm(AXES, axis=1, keepdims=True)
FIRMWARE_KP = np.array((.60, .75755102))
POINT, CIRCLE, EIGHT, PATH, LASER = ('定点', '圆', '八字', '手绘', '激光')
CSV_FIELDS = ('time_s', 'mode', 'ball_x_mm', 'ball_y_mm', 'target_x_mm', 'target_y_mm',
              'servo_x_deg', 'servo_y_deg', 'detected', 'kp', 'kd')
BG, DARK, LIGHT = '#f0f3f4', '#10242c', '#ffffff'


def camera_to_board(points, matrix):
    return cv2.perspectiveTransform(np.float32(points).reshape(-1, 1, 2), matrix).reshape(-1, 2)


def target_packet(ball, target, velocity, frame_dt, level, kp, kd, *, entering=False):
    measured = AXES @ (ball - CENTER) / 10
    error = np.clip(AXES @ (target - ball) / 10, -5.0, 5.0)
    speed = np.clip(AXES @ velocity / 10, -6.0, 6.0)
    # Upstream PWM is centered at a fixed factory offset. Encode our mechanical
    # level as a reference bias. The STM32 still evaluates P and D and drives PWM.
    reference = measured + (error * kp + np.asarray(level)) / FIRMWARE_KP
    payload = bytearray(97)
    struct.pack_into('<5f', payload, 0, .04, *reference, *speed)
    payload[36] = 3  # Automatic; control and trajectory fields remain PID / point.
    struct.pack_into('<2f', payload, 48, *measured)
    # In upstream PID mode Y uses the parameters stored in the PV slots.
    struct.pack_into('<6f', payload, 56, FIRMWARE_KP[0], 0.0, kd, FIRMWARE_KP[1], kd,
                     0.0 if entering else .78)
    struct.pack_into('<f', payload, 92, frame_dt)
    payload[96] = 1
    return b'\xaa\x55' + payload + bytes((reduce(xor, payload, 0),))


def contour_center(mask, minimum, maximum, circularity, previous=None, expected_area=None):
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    for contour in contours:
        area = cv2.contourArea(contour)
        if not minimum <= area <= maximum:
            continue
        length = cv2.arcLength(contour, True)
        if length == 0 or 4 * np.pi * area / length**2 < circularity:
            continue
        moment = cv2.moments(contour)
        point = np.array((moment['m10'], moment['m01'])) / moment['m00']
        distance = np.linalg.norm(point - previous) if previous is not None else 0.0
        score = abs(np.log(area / expected_area)) * 35 if expected_area else 0.0
        candidates.append((distance + score, point))
    return min(candidates, key=lambda candidate: candidate[0])[1] if candidates else None


def track(warped, previous=None, find_laser=False):
    hsv = cv2.cvtColor(warped, cv2.COLOR_BGR2HSV)
    white = cv2.inRange(hsv, (0, 0, 157), (179, 105, 255))
    white[:12] = white[-12:] = white[:, :12] = white[:, -12:] = 0
    kernel = np.ones((3, 3), dtype=np.uint8)
    white = cv2.morphologyEx(white, cv2.MORPH_OPEN, kernel)
    white = cv2.morphologyEx(white, cv2.MORPH_CLOSE, kernel)
    ball = contour_center(white, 390, 2550, .69, previous, 1250)
    if ball is not None and previous is not None and np.linalg.norm(ball - previous) > 45:
        ball = None
    if not find_laser:
        return ball, None
    red = (cv2.inRange(hsv, (0, 105, 190), (12, 255, 255)) |
           cv2.inRange(hsv, (166, 105, 190), (179, 255, 255)))
    red[:18] = red[-18:] = red[:, :18] = red[:, -18:] = 0
    return ball, contour_center(red, 2, 110, .28, expected_area=12)


class Camera:
    def __init__(self):
        self.latest = None
        self.message = '正在连接外接摄像头…'
        self.stop = Event()
        Thread(target=self.capture, daemon=True).start()

    def capture(self):
        entries = [camera for camera in enumerate_cameras(cv2.CAP_MSMF)
                   if (camera.vid, camera.pid) == (0x0C45, 0x6368)]
        if len(entries) != 1:
            self.message = '未找到亚博外接 USB 摄像头'
            return
        cap = cv2.VideoCapture(entries[0].index, cv2.CAP_MSMF)
        try:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
            cap.set(cv2.CAP_PROP_FPS, 30)
            first_deadline = monotonic() + 5
            while not self.stop.is_set():
                okay, frame = cap.read()
                if okay and frame is not None and frame.max() > 8:
                    self.latest = (monotonic(), frame)
                elif self.latest is None and monotonic() > first_deadline:
                    self.message = '外接摄像头暂无图像，请检查接线或关闭其他预览'
                    return
                else:
                    sleep(.025)
        finally:
            cap.release()


class Demo:
    def __init__(self, root):
        self.root = root
        self.root.title('板球控制台 · SeniorX52 复现')
        self.root.geometry('1200x760')
        self.root.minsize(960, 650)
        self.root.configure(background=BG)
        self.camera = Camera()
        self.link = None
        self.active = False
        self.last_reply_at = 0.0
        self.last_frame = 0.0
        self.started = 0.0
        self.last_seen = 0.0
        self.ball = self.laser = self.setpoint = None
        self.velocity = np.zeros(2)
        self.goal = CENTER.copy()
        self.corners = PREVIEW_CORNERS.copy()
        self.picking = None
        self.path = []
        self.measurements = deque(maxlen=8)
        self.rows = []
        self.angles = None
        self.level = DEFAULT_LEVEL
        self.last_send = 0.0
        self.entering = True
        self.status = tk.StringVar(value='正在连接外接摄像头…')
        self.readout = tk.StringVar(value='等待画面')
        self.mode = tk.StringVar(value=POINT)
        self.kp = tk.DoubleVar(value=.40)
        self.kd = tk.DoubleVar(value=.42)
        self.x = tk.StringVar(value=str(DEFAULT_LEVEL[0]))
        self.y = tk.StringVar(value=str(DEFAULT_LEVEL[1]))
        self.build_ui()
        self.connect()
        root.protocol('WM_DELETE_WINDOW', self.close)
        root.bind('<Escape>', lambda _event: self.park('已回平'))
        root.after(25, self.tick)

    def build_ui(self):
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(1, weight=1)
        header = tk.Frame(self.root, background=BG)
        header.grid(row=0, column=0, sticky='ew', padx=18, pady=(14, 10))
        tk.Label(header, text='板球控制台', font=('Microsoft YaHei UI', 20, 'bold'), fg=DARK,
                 bg=BG).pack(side='left')
        tk.Label(header, textvariable=self.status, font=('Microsoft YaHei UI', 11), fg=DARK,
                 bg=BG, wraplength=760, justify='left').pack(side='left', padx=18)
        body = tk.Frame(self.root, background=BG)
        body.grid(row=1, column=0, sticky='nsew', padx=18, pady=(0, 16))
        body.columnconfigure(0, weight=1)
        body.rowconfigure(0, weight=1)
        self.view = tk.Canvas(body, background='#0d171d', highlightthickness=0)
        self.view.grid(row=0, column=0, sticky='nsew', padx=(0, 12))
        self.view.bind('<ButtonPress-1>', self.click)
        self.view.bind('<B1-Motion>', self.drag)
        side = ttk.Frame(body, padding=(12, 12))
        side.grid(row=0, column=1, rowspan=2, sticky='ns')
        side.columnconfigure((0, 1), weight=1)

        def span(widget, row):
            widget.grid(row=row, column=0, columnspan=2, sticky='ew', pady=4)

        span(ttk.Label(side, text='STM32 自动控制', font=('Microsoft YaHei UI', 13, 'bold')), 0)
        span(ttk.Label(side, text='选择目标', padding=(0, 5)), 1)
        select = ttk.Combobox(side, textvariable=self.mode, values=(POINT, CIRCLE, EIGHT, PATH, LASER),
                              state='readonly', width=22)
        span(select, 2)
        select.bind('<<ComboboxSelected>>', self.change_mode)
        self.start_button = ttk.Button(side, text='启动自动控制', command=self.start)
        span(self.start_button, 3)
        span(ttk.Button(side, text='停止并回平  ·  Esc', command=lambda: self.park('已回平')), 4)
        span(ttk.Button(side, text='重选四角', command=self.pick_corners), 5)
        span(ttk.Separator(side), 6)
        span(ttk.Label(side, text='水平舵角（度）'), 7)
        for col, label, var in ((0, 'X', self.x), (1, 'Y', self.y)):
            ttk.Label(side, text=label).grid(row=8, column=col, sticky='w')
            ttk.Entry(side, textvariable=var, width=8).grid(row=9, column=col, sticky='ew', padx=(0, 4))
        span(ttk.Button(side, text='应用水平角', command=self.apply_level), 10)
        span(ttk.Label(side, text='在线调参  ·  P 推力 / D 制动'), 11)
        for row, label, var, low, high in ((12, 'P', self.kp, .25, .65), (13, 'D', self.kd, 0, .55)):
            ttk.Label(side, text=label).grid(row=row, column=0, sticky='w')
            ttk.Scale(side, variable=var, from_=low, to=high, length=128).grid(row=row, column=1, sticky='ew')
        span(ttk.Separator(side), 14)
        span(ttk.Button(side, text='导出实验 CSV', command=self.export), 15)
        span(ttk.Label(side, text='绿圈为球　橙十字为目标\n定点模式点板面，手绘模式拖鼠标',
                       wraplength=235, padding=(0, 8)), 16)
        self.plot = tk.Canvas(body, height=122, background=LIGHT, highlightthickness=0)
        self.plot.grid(row=1, column=0, sticky='ew', padx=(0, 12), pady=(8, 0))
        self.overlay = None
        self.preview_image = None
        self.display_rect = None

    def connect(self):
        ports = [port.device for port in comports() if (port.vid, port.pid) == (0x1A86, 0x7523)]
        if len(ports) != 1:
            return False
        try:
            self.link = serial.Serial(ports[0], 921600, timeout=0, write_timeout=.12)
            return True
        except serial.SerialException:
            return False

    def send(self, *, packet=None):
        if self.link is None and not self.connect():
            self.status.set('CH340 串口未连通。检查 USB 后可再次启动。')
            return False
        try:
            if packet is None:
                send_pose(self.link, self.level)
            else:
                self.link.write(packet)
            self.last_send = monotonic()
            return True
        except (serial.SerialException, OSError) as error:
            self.link.close()
            self.link = None
            self.active = False
            self.start_button.state(['!disabled'])
            self.status.set(f'串口连接中断 · {error}')
            return False

    def park(self, message):
        self.active = False
        self.entering = True
        self.start_button.state(['!disabled'])
        if self.send():
            self.status.set(message)
            return True
        return False

    def apply_level(self):
        try:
            candidate = (float(self.x.get()), float(self.y.get()))
        except ValueError:
            self.status.set('请填两个数字作为水平舵角')
            return
        if not all(-24 <= angle <= 24 for angle in candidate):
            self.status.set('水平舵角须在 ±24° 内')
            return
        self.level = candidate
        self.park(f'已发送手动水平角  X {candidate[0]:g}°  Y {candidate[1]:g}°')

    def start(self):
        now = monotonic()
        if self.picking is not None or self.ball is None or now - self.last_seen > .20:
            self.status.set('先确认四角，并让预览稳定圈住板上的白色乒乓球')
            return
        if np.linalg.norm(self.ball - CENTER) > 92:
            self.status.set('请先把球放回板中心附近')
            return
        if self.mode.get() == PATH and len(self.path) < 2:
            self.status.set('在板面上按住鼠标画一条线，再启动')
            return
        if self.mode.get() == LASER and self.laser is None:
            self.status.set('激光点还未识别。把光点移到板中央附近。')
            return
        if not self.send():
            return
        self.started = self.phase_start = now
        self.last_reply_at = now
        self.active = True
        self.setpoint = self.ball.copy()
        self.start_button.state(['disabled'])
        self.status.set('自动运行中 · STM32 计算舵角')

    def pick_corners(self):
        if self.active:
            self.park('已回平')
        self.picking = []
        self.status.set('按顺序点板的左上、右上、右下、左下')

    def click(self, event):
        if self.display_rect is None:
            return
        left, top, width, height = self.display_rect
        fraction = np.array(((event.x - left) / width, (event.y - top) / height))
        if np.any(fraction < 0) or np.any(fraction > 1):
            return
        if self.picking is not None:
            self.picking.append(fraction)
            if len(self.picking) < 4:
                self.status.set(f'接着点板的{CORNER_NAMES[len(self.picking)]}角')
                return
            polygon = np.float32(self.picking)
            self.picking = None
            if cv2.contourArea(polygon, oriented=True) < .10 or not cv2.isContourConvex(polygon):
                self.status.set('四角顺序或范围有误，请从左上开始顺时针重选')
                return
            self.corners = polygon
            self.measurements.clear()
            self.ball = None
            self.status.set('四角已更新 · 请看预览是否圈住白球')
            return
        if self.mode.get() == PATH:
            if self.active:
                self.park('已回平 · 可以重画路线')
            self.path.clear()
        self.set_clicked_target(fraction)

    def drag(self, event):
        if self.mode.get() == PATH and self.picking is None and self.display_rect is not None:
            l, t, w, h = self.display_rect
            self.set_clicked_target(((event.x - l) / w, (event.y - t) / h))

    def set_clicked_target(self, fraction):
        if not hasattr(self, 'warp'):
            return
        point = camera_to_board([np.asarray(fraction) * self.frame_size], self.warp)[0]
        if np.any(point < 0) or np.any(point >= BOARD):
            return
        offset = point - CENTER
        point = CENTER + offset * min(1, 88 / max(np.linalg.norm(offset), 1))
        if self.mode.get() == POINT:
            self.goal = point
        elif self.mode.get() == PATH and (not self.path or np.linalg.norm(self.path[-1] - point) > 3):
            self.path.append(point)

    def change_mode(self, _event):
        if self.active:
            self.park('已回平 · 选好新目标后再启动')
        else:
            instructions = {POINT: '点板面选目标，或使用默认中心', CIRCLE: '准备绕圆 · 半径 30 mm，周期 12 秒',
                            EIGHT: '准备绕八字 · 周期 16 秒', PATH: '在板面上按住鼠标拖出路线',
                            LASER: '把红色激光点放到板中央附近'}
            self.status.set(instructions[self.mode.get()])

    def trajectory(self, elapsed):
        mode = self.mode.get()
        if mode == CIRCLE:
            phase = elapsed * 2 * np.pi / 12
            return CENTER + 30 * np.array((np.cos(phase), np.sin(phase)))
        if mode == EIGHT:
            phase = elapsed * 2 * np.pi / 16
            return CENTER + 35 * np.array((np.sin(phase), np.sin(phase) * np.cos(phase)))
        if mode == PATH and len(self.path) >= 2:
            points = np.asarray(self.path)
            lengths = np.r_[0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
            return np.array([np.interp(elapsed * 19, lengths, axis) for axis in points.T])
        if mode == LASER:
            if self.laser is None:
                return self.setpoint if self.setpoint is not None else CENTER
            delta = self.laser - CENTER
            return CENTER + delta * min(1, 88 / max(1, np.linalg.norm(delta)))
        return self.goal

    def process(self, stamp, frame):
        frame_dt = np.clip(stamp - self.last_frame, .010, .12)
        self.last_frame = stamp
        self.frame_size = np.float32((frame.shape[1], frame.shape[0]))
        corners = self.corners * self.frame_size
        self.warp = cv2.getPerspectiveTransform(corners, BOARD_CORNERS)
        inverse = cv2.getPerspectiveTransform(BOARD_CORNERS, corners)
        warped = cv2.warpPerspective(frame, self.warp, (BOARD, BOARD))
        prior = self.measurements[-1][1] if self.measurements and stamp - self.last_seen < .20 else None
        self.ball, self.laser = track(warped, prior, self.mode.get() == LASER)
        if self.ball is None:
            if stamp - self.last_seen > .16:
                self.measurements.clear()
                self.velocity[:] = 0
        else:
            self.last_seen = stamp
            self.measurements.append((stamp, self.ball))
            if len(self.measurements) >= 4:
                old_time, old_pos = self.measurements[0]
                if stamp - old_time > .060:
                    self.velocity = self.velocity * .4 + .6 * (self.ball - old_pos) / (stamp - old_time)

        if self.active:
            kp, kd = self.kp.get(), self.kd.get()
            if self.ball is None:
                if stamp - self.last_seen > .25:
                    self.park('已回平 · 丢球，请重新放球再启动')
                else:
                    self.send()
            elif np.linalg.norm(self.ball - CENTER) > 118:
                self.park('已回平 · 球离开试验范围')
            else:
                desired = self.trajectory(stamp - self.phase_start)
                offset = desired - self.setpoint
                self.setpoint += offset * min(1, 25 * frame_dt / max(1.e-6, np.linalg.norm(offset)))
                self.send(packet=target_packet(self.ball, self.setpoint, self.velocity, frame_dt, self.level,
                                               kp, kd, entering=self.entering))
                self.entering = False
            logged_ball = self.ball - CENTER if self.ball is not None else ('', '')
            logged_target = self.setpoint - CENTER
            self.rows.append((round(stamp - self.started, 4), self.mode.get(), *logged_ball,
                              *logged_target, *(self.angles or ('', '')), self.ball is not None, kp, kd))

        annotated = frame.copy()
        cv2.polylines(annotated, [corners.astype(int)], True, (205, 215, 88), 2, cv2.LINE_AA)
        for index, vertex in enumerate(corners):
            cv2.circle(annotated, tuple(vertex.astype(int)), 6, (205, 215, 88), -1)
            cv2.putText(annotated, str(index + 1), tuple(vertex.astype(int) + (9, -8)),
                        cv2.FONT_HERSHEY_SIMPLEX, .75, (205, 215, 88), 2)
        if self.picking:
            for point in self.picking:
                cv2.circle(annotated, tuple((point * self.frame_size).astype(int)), 9, (40, 220, 255), -1)
        if self.mode.get() == PATH and len(self.path) >= 2:
            cv2.polylines(annotated, [camera_to_board(self.path, inverse).astype(int)], False,
                          (40, 180, 255), 3, cv2.LINE_AA)
        planned = self.setpoint if self.active else self.goal
        destination = camera_to_board([planned], inverse)[0]
        cv2.drawMarker(annotated, tuple(destination.astype(int)), (50, 180, 255), cv2.MARKER_CROSS, 31, 3)
        for point, color in ((self.ball, (105, 252, 102)), (self.laser, (55, 65, 255))):
            if point is not None:
                pixel = camera_to_board([point], inverse)[0]
                cv2.circle(annotated, tuple(pixel.astype(int)), 27, color, 3, cv2.LINE_AA)
        self.display(annotated)

    def display(self, frame):
        h, w = frame.shape[:2]
        view_w, view_h = max(self.view.winfo_width(), 1), max(self.view.winfo_height(), 1)
        scale = min(view_w / w, view_h / h)
        width, height = max(1, round(w * scale)), max(1, round(h * scale))
        left, top = (view_w - width) // 2, (view_h - height) // 2
        self.display_rect = (left, top, width, height)
        converted = cv2.cvtColor(cv2.resize(frame, (width, height)), cv2.COLOR_BGR2RGB)
        self.preview_image = ImageTk.PhotoImage(Image.fromarray(converted))
        if self.overlay is None:
            self.overlay = self.view.create_image(left, top, anchor='nw', image=self.preview_image)
        else:
            self.view.coords(self.overlay, left, top)
            self.view.itemconfigure(self.overlay, image=self.preview_image)

    def update_plot(self):
        self.plot.delete('data')
        w, h = self.plot.winfo_width(), self.plot.winfo_height()
        status = '白球已识别' if self.ball is not None else '白球未识别'
        if self.angles is not None:
            status += f'  |  回传舵角 {self.angles[0]:+.1f}° / {self.angles[1]:+.1f}°'
        status += f'  |  P {self.kp.get():.2f}   D {self.kd.get():.2f}'
        self.plot.create_text(14, 14, text=status, anchor='w', fill=DARK, tags='data')
        for i, axis in enumerate(('X', 'Y')):
            left = i * w / 2 + 13
            span = w / 2 - 26
            self.plot.create_text(left, 33, text=f'{axis}  ·  实际（绿） / 目标（橙）', anchor='w',
                                  fill=DARK, tags='data')
            self.plot.create_line(left, 78, left + span, 78, fill='#c0cace', tags='data')
            rows = self.rows[-160:]
            for col, color in ((2 + i, '#147458'), (4 + i, '#ad5200')):
                points = [(left + j * span / 159, 78 - float(row[col]) * (h - 55) / 235)
                          for j, row in enumerate(rows) if row[col] != '']
                if len(points) > 1:
                    self.plot.create_line(*[value for pt in points for value in pt], fill=color, width=2, tags='data')

    def tick(self):
        now = monotonic()
        if self.link is not None:
            try:
                data = self.link.read_all()
                if data:
                    reply = read_pose(data)
                    if reply is not None:
                        self.last_reply_at = now
                        self.angles = reply
            except (serial.SerialException, OSError):
                self.active = False
                self.link.close()
                self.link = None
                self.start_button.state(['!disabled'])
                self.status.set('串口已断开 · 检查 CH340')
        capture = self.camera.latest
        if capture is not None:
            stamp, frame = capture
            if self.active and (now - stamp > .4 or now - self.last_reply_at > .55):
                self.park('已发送回平 · 摄像头或串口数据停止更新')
            if stamp != self.last_frame:
                if self.last_frame == 0:
                    self.status.set('全景预览已就绪 · 核对四角，放球后点启动')
                    print(f'PREVIEW {frame.shape[1]}x{frame.shape[0]} STM32={self.link is not None}', flush=True)
                try:
                    self.process(stamp, frame)
                except (cv2.error, ValueError, tk.TclError) as error:
                    self.park(f'画面处理异常 · {error}')
                if len(self.measurements) >= 4 and not getattr(self, 'tracked_once', False):
                    self.tracked_once = True
                    print('WHITE BALL TRACKED in four frames', flush=True)
        else:
            self.status.set(self.camera.message)
        if now - getattr(self, 'plot_updated', 0) > .25:
            self.update_plot()
            self.plot_updated = now
        self.root.after(23, self.tick)

    def export(self):
        if not self.rows:
            self.status.set('完成一次自动试验后即可导出数据')
            return
        if self.active:
            self.park('已回平 · 正在导出')
        file = filedialog.asksaveasfilename(defaultextension='.csv', initialfile='板球实验.csv',
                                           filetypes=[('CSV', '*.csv')])
        if file:
            with Path(file).open('w', encoding='utf-8-sig', newline='') as stream:
                writer = csv.writer(stream)
                writer.writerow(CSV_FIELDS)
                writer.writerows(self.rows)
            self.status.set(f'已导出 {len(self.rows)} 行实验数据')

    def close(self):
        if self.active:
            self.park('已回平')
        self.camera.stop.set()
        if self.link is not None:
            self.link.close()
        self.root.destroy()


if __name__ == '__main__':
    cv2.setLogLevel(0)
    window = tk.Tk()
    Demo(window)
    window.mainloop()
