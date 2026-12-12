"""滚球板上位机。负责识别球、生成控制报文和管理演示状态。

每帧的调用顺序是 Camera.capture() 取图 → Demo.tick() 检查新帧 →
Demo.process() 找球、测速和更新目标 → target_packet() 打包 → Demo.send() 发串口。
沿用 SeniorX52 的 STM32 PID 固件，由单片机计算舵角并输出 PWM。
"""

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


# 版本标记，以及台面拉正后的图像尺寸和板心坐标。
DEMO_VARIANT = "B-precise"
BOARD = 300
CENTER = np.full(2, BOARD / 2, dtype=float)

# 启动时 run.py 会读取保存的标定，覆盖这里的默认水平角和相机四角。
DEFAULT_LEVEL = (-14.5, -11.0)
# 相机里的四角用画面宽、高的比例表示，顺序与拉正后的四角一一对应。
PREVIEW_CORNERS = np.float32(((.201, .100), (.686, .057), (.708, .909), (.227, .940)))
CORNER_NAMES = ('左上', '右上', '右下', '左下')
BOARD_CORNERS = np.float32(((0, 0), (299, 0), (299, 299), (0, 299)))

# RESPONSE 描述两只舵机每偏转一度时球在板面 X、Y 方向的加速度。
# 求逆得到从板面到舵机的映射，再把每一行归一成单位长度，用于投影误差和球速。
AXES = np.linalg.inv(RESPONSE)
AXES /= np.linalg.norm(AXES, axis=1, keepdims=True)
# 五次小球实测中，X 舵机还会给球一个向左的加速度。
# 定点版取实测拟合值的中位数，更新对应系数，单位为 mm/s² 每度。
point_response = RESPONSE.copy()
point_response[0, 0] = -14.2
POINT_AXES = np.linalg.inv(point_response)
POINT_AXES /= np.linalg.norm(POINT_AXES, axis=1, keepdims=True)

# 上位机用这两个增益反算固件所需的参考位置，并把它们随报文下发。
FIRMWARE_KP = np.array((.60, .75755102))
POINT_ANGLE_LIMIT = 6.0  # 控制输出相对水平角的限幅，单位为度。
POINT_LOAD_LIMIT = np.array([3.0, 3.0])  # X、Y 轴的负载补偿上限，单位为度。

# 补偿与保护开关。某个开关是否参与计算，还取决于函数实际走到的分支。
SOFT_TRIM = True
CENTER_BIAS = True
LOWER_GUARD = True
RETURN_LEAD = True
RETURN_LEAD_GAIN = .045
RETURN_SEED = True
RETURN_XY = True
RETURN_REST = True
RIM_GUARD = True
EARLY_BOTTOM = True
BOTTOM_RECOVERY = True
BOTTOM_PULL_MAX = 5.5
BOTTOM_RIM_START = 65.0
BOTTOM_BRAKE_MARGIN = 45.0
RIGHT_BALANCE = True
HOME_RETURN = True
CORNER_HOLD = True
PRECISE_POINT = True

# 定点纠偏和静止保持的初始参数。加载路线时会更新其中的 P、D、I 和测速跨度。
POINT_P_SCALE = 2.75
POINT_D_SCALE = 1.16
POINT_I_RATE = .034
EXTRA_SCALE = NEAR_D = 1.
FIT_SPAN = .085
FINE_GAIN = 0.
QUIET = 0.
ADAPT = 0.

# 跟踪移动目标时的偏置和前馈参数。偏置初值拟合自顺时针实测 e8eff3c5 和 cbdc9fd7。
DRAW_LEVEL_OFFSET = np.array([-1.52, .38])
DRAW_CFG = {}
DRAW_PERIOD = 24.
FEED = 1.
ACCEL = 0.
DRAW_TILT_MAP = np.array([[.46, -.36], [.31, .33]])
# 特定目标附近的保持偏置，相对水平角，由实测 03f2c260 的舵角回报估计。
CORNER_TILTS = {(-1, 1): (-2.70, -.45), (-1, -1): (1., -1.30),
                (1, -1): (.45, 1.20)}
HOME_TILT = np.array([-.90, 0.])
RIGHT_EQUILIBRIUM = {1: (-2.30, 1.), -1: (.25, 1.25)}
# 针对这套台架和旧白球调出的各象限起始偏置，单位为度。
QUADRANT_SEEDS = {(-1, 1): (-1.0, -.05), (-1, -1): (0., -.75),
                  (1, -1): (.2, 1.1)}
RETURN_X_GAIN = .035
RETURN_START = np.array([-1.65, .60])
LOWER_GUARD_MAX = 3.5
CENTER_BIAS_RANGE_MM = 50.0
CENTER_BIAS_LIMIT_FRACTION = 0.5
# 分别解出沿板面纵向、横向施力所需的两轴舵角比例。
# 两只舵机用同一个系数缩放，限幅时也能保留这组比例。
VERTICAL_PAIR = np.linalg.solve(point_response, [0., 1.])
VERTICAL_PAIR /= np.max(np.abs(VERTICAL_PAIR))
HORIZONTAL_PAIR = np.linalg.solve(point_response, [1., 0.])
HORIZONTAL_PAIR /= np.max(np.abs(HORIZONTAL_PAIR))




# 定点用到的补偿限幅、制动预测和停稳门槛。
POINT_NEAR_TRIM_LIMIT = 3.6
POINT_FAR_TRIM_LIMIT = 5.2
POINT_TRIM_DEADBAND = .8  # 投影到舵机各轴后，小于此值的位置误差不累加补偿，单位为 mm。
POINT_MAX_KD = .55
POINT_MAX_ROLL_SPEED = 45.0  # 定点参考球速上限，单位为 mm/s。
POINT_BRAKING_ACCEL = 90.0  # 台架制动减速度的保守估计，单位为 mm/s²。
POINT_RESPONSE_TIME = .24  # 摄像头和台面动作的合计响应时间，单位为秒。
BALL_CONTROL_RADIUS = 118  # 普通轨迹模式允许的板心半径，单位为 mm。
POINT_BOARD_MARGIN = 12  # 定点允许范围与任一板边的最小距离，单位为 mm。
POINT_BRAKE_MARGIN = 30  # 预测球位与它正靠近的板边之间的制动门槛，单位为 mm。
POINT_HOLD_RADIUS = 5  # 进入定点保持时距目标的最大距离，单位为 mm。
POINT_HOLD_SPEED = 15  # 允许进入定点保持的球速上限，单位为 mm/s。
MIN_WHITE_BALL_AREA = 240  # 台面拉正为 300 × 300 后，白球候选轮廓的最小像素面积。

# 基础模式名称、导出列名和桌面界面配色。
POINT, PATH = '定点', '手绘'
CSV_FIELDS = ('time_s', 'mode', 'ball_x_mm', 'ball_y_mm', 'target_x_mm', 'target_y_mm',
              'servo_x_deg', 'servo_y_deg', 'detected', 'kp', 'kd', 'trim_x_deg', 'trim_y_deg',
              'point_holding', 'edge_braking', 'point_reacquiring', 'load_bias_x_deg', 'load_bias_y_deg',
              'lower_guard_deg', 'rim_x_deg', 'rim_y_deg',
              'velocity_x_mm_s', 'velocity_y_mm_s', 'velocity_age_s')
BG, DARK, LIGHT = '#f0f3f4', '#10242c', '#ffffff'


# 按传入的透视矩阵变换点坐标。传正向矩阵用于标定，传逆矩阵用于画预览。
def camera_to_board(points, matrix):
    return cv2.perspectiveTransform(np.float32(points).reshape(-1, 1, 2), matrix).reshape(-1, 2)


# 把距目标的远近换算成 0～1 的权重，用来选择定点微调的上限。
def point_approach_fraction(ball, target):
    distance = np.linalg.norm(target - ball)
    return float(np.clip((distance - 3) / 25, 0, 1))


# 同时看当前距离、球速和 0.15 秒后的预计位置，判断能否进入或维持低速保持。
def point_can_hold(ball, goal, velocity, holding):
    offset = ball - goal
    radius = POINT_HOLD_RADIUS + (1 if holding else 0)
    return (np.linalg.norm(velocity) <= POINT_HOLD_SPEED
            and np.linalg.norm(offset) <= radius
            and np.linalg.norm(offset + .15 * velocity) <= radius)


# 检查一个点是否落在留出板边余量后的有效范围内。
def point_inside_board(position):
    return np.all(position >= POINT_BOARD_MARGIN) and np.all(position <= BOARD - 1 - POINT_BOARD_MARGIN)


# 用当前球速预测近未来的位置，判断是否要暂停追目标、优先制动。
def point_needs_edge_braking(ball, velocity, target=None):
    predicted = ball + .25 * velocity
    recover = (BOTTOM_RECOVERY and target is not None and
               ball[1] - target[1] > 25 and velocity[1] <= 5)
    if EARLY_BOTTOM and not recover and velocity[1] > -25:
        # 靠近下边时，小幅反向滚动仍可能冲边，因此继续制动。
        if BOARD - 1 - max(ball[1], predicted[1]) < BOTTOM_BRAKE_MARGIN:
            return True
    toward_low_edge = (velocity < 0) & (predicted < POINT_BRAKE_MARGIN)
    toward_high_edge = (velocity > 0) & (predicted > BOARD - 1 - POINT_BRAKE_MARGIN)
    if recover:
        # 球开始向内回滚时允许恢复追目标，rim_adjustment() 仍可提供边缘保护。
        toward_high_edge[1] = False
    return np.any(toward_low_edge | toward_high_edge)


# 从带时间戳的球心记录拟合 X、Y 球速，样本跨度不足时返回 None。
def estimate_point_velocity(measurements, *, allow_sparse=False):
    """把近期位置拟合成随时间变化的直线，用直线的斜率作为速度。"""
    end = measurements[-1][0]
    if PRECISE_POINT:
        # 台架实测约 12～20 帧每秒，优先用短窗口，减少速度反馈滞后。
        fit = []
        for stamp, position in reversed(measurements):
            if end-stamp > .22:
                break
            fit.append((stamp-end, position))
            if end-stamp >= FIT_SPAN:
                times = np.array([t for t, _ in fit])
                times -= times.mean()
                return times @ np.array([p for _,p in fit]) / (times @ times)
        return None
    recent = [(stamp - end, position) for stamp, position in measurements if end - stamp <= .18]
    adaptive = BOTTOM_RECOVERY or allow_sparse
    if adaptive and (len(recent) < 4 or recent[0][0] > -.14):
        # 相机较慢时，180 毫秒内可能凑不到四帧。
        # 从最近一帧向前找，凑满至少三个样本和需要的时间跨度即停止。
        recent = []
        for stamp, position in reversed(measurements):
            if end - stamp > .30:
                break
            recent.append((stamp - end, position))
            if len(recent) >= 3 and end - stamp >= .14:
                break
        recent.reverse()
    times = np.array([stamp for stamp, _ in recent])
    if len(times) < (3 if adaptive else 4) or times[-1] - times[0] < .14:
        return None
    positions = np.array([position for _, position in recent])
    times -= times.mean()
    return (times @ positions) / (times @ times)


# 根据离目标的距离和球速，给新增的积分补偿算一个 0～1 的倍率。
def rest_gain(ball, target, velocity):
    """球接近停稳时减缓继续累加，已有补偿和 P、D 项仍照常使用。"""
    if not RETURN_REST:
        return 1.
    offset = target - CENTER
    region = max(np.clip((50 - np.linalg.norm(offset)) / 15, 0, 1),
                 np.clip((min(offset) - 30) / 20, 0, 1))
    pause_extension = .75 * corner_weight(target) if CORNER_HOLD else 0.
    near = np.clip((6.0 + pause_extension - np.linalg.norm(ball - target)) / 2, 0, 1)
    slow = np.clip((6.0 - np.linalg.norm(velocity)) / 3, 0, 1)
    return 1. - (1. if RIM_GUARD else region) * near * slow


# 目标越靠近板心，回中补偿的权重越大。关闭回中补偿时返回零。
def home_weight(target):
    return float(np.clip((30. - np.linalg.norm(target-CENTER))/20., 0, 1)) if HOME_RETURN else 0.


# 更新旧定点分支的微调偏置。精确定点分支会在这里直接返回两轴零值。
def update_point_trim(trim, ball, target, velocity, frame_dt):
    """球卡住时沿误差方向逐步加力，补偿正在推着球滚动时逐步卸掉。"""
    if PRECISE_POINT:
        return np.zeros(2)  # 精确定点统一由 point_load_compensation() 累加补偿。
    error = POINT_AXES @ (target - ball)
    direction = np.sign(error)
    axis_velocity = POINT_AXES @ velocity
    off_target = np.clip((np.abs(error) - POINT_TRIM_DEADBAND) / 12, 0, 1)
    # 两轴各自判断球速，1～4 mm/s 之间逐渐减小新增加的补偿。
    motion = np.clip((np.abs(axis_velocity) - 1.0) / 3.0, 0, 1)
    step = direction * 2.2 * off_target * (1 - motion) * frame_dt
    if RETURN_REST:
        step *= rest_gain(ball, target, velocity)
    if HOME_RETURN:
        # 实测板心附近卡在约 6 mm 误差时，两处补偿会同时累加，因此压低这一处。
        step *= 1 - .55 * home_weight(target) * np.clip((15.-np.linalg.norm(target-ball))/9., 0, 1)
    if SOFT_TRIM:
        # 保留一点纠偏，让快停住的球还能消掉小偏差。
        near = np.clip((5.0 - np.linalg.norm(target - ball)) / 1.5, 0, 1)
        slow = np.clip((5.0 - np.linalg.norm(velocity)) / 3.0, 0, 1)
        step *= 1 - 0.8 * near * slow
    correcting = (trim * error >= 0) & (off_target > 0)
    drives_motion = trim * axis_velocity > 0
    decay = np.maximum(np.where(correcting, 0.0, 5.0), 6.0 * motion * drives_motion)
    # 限制每帧卸掉的补偿量，避免舵角突然回跳。
    release = np.minimum(np.abs(trim) * -np.expm1(-decay * frame_dt), 7.0 * frame_dt)
    fraction = point_approach_fraction(ball, target)
    limit = POINT_NEAR_TRIM_LIMIT + fraction * (POINT_FAR_TRIM_LIMIT - POINT_NEAR_TRIM_LIMIT)
    return np.clip(trim - np.sign(trim) * release + step, -limit, limit)


# 根据目标离已标定角点的距离，计算该角点保持偏置的使用比例。
def corner_weight(target):
    offset = target - CENTER
    if tuple(np.sign(offset)) not in CORNER_TILTS:
        return 0.
    return float(np.clip((25. - np.linalg.norm(np.abs(offset) - 68.)) / 15., 0., 1.))


# 取目标附近实测的保持偏置，同时返回该偏置在当前位置的使用权重。
def right_equilibrium(target):
    offset = target - CENTER
    if CORNER_HOLD:
        weight = corner_weight(target)
        if weight > 0:
            return weight, np.asarray(CORNER_TILTS[tuple(np.sign(offset))])
    side = 1 if offset[1] >= 0 else -1
    weight = np.clip((25. - np.linalg.norm(offset - [68., side*68.])) / 15., 0., 1.)
    return weight, np.asarray(RIGHT_EQUILIBRIUM[side])


import draw_path, routes

# 随路线进度更新纠偏参数，回中收尾时逐步切换到静止保持的那组参数。
def draw_home(elapsed):
    """板心保持或鼠标点选模式直接使用保持参数，路线模式按进度过渡。"""
    global POINT_P_SCALE, POINT_D_SCALE, POINT_I_RATE, NEAR_D, FINE_GAIN, ADAPT, QUIET
    w = min(1., max(0., elapsed-1-DRAW_PERIOD))
    if DRAW_CFG.get('stage') in ('hold','click'):
        w = 1.
    POINT_P_SCALE,POINT_D_SCALE,POINT_I_RATE = (
        (1-w)*DRAW_CFG[k]+w*v for k,v in zip(("p","d","i"),(3.35,1.36,.035)))
    NEAR_D,FINE_GAIN,ADAPT,QUIET = 1-.13*w,.22*w,.32*w,.28*w


# 在球快停稳时，用最近的舵角回报估计仍在生效的动作，避免连续补同一脚。
def settling_trim(history, stamp, pose, distance, speed, reference):
    """比较短时和较长时间的舵角均值，保留稳定的水平偏置。

    大幅运动或回报中断时清空历史。边缘制动走单独的分支。
    """
    if (reference>=10 or distance>=23 or speed>=60 or
            (history and stamp-history[-1][0]>.16)):
        history.clear()
        return np.zeros(2)
    history.append((stamp,np.asarray(pose)))
    while stamp-history[0][0]>.65:
        history.pop(0)
    recent=np.mean([v for t,v in history if stamp-t<.11],axis=0)
    average=np.mean([v for t,v in history],axis=0)
    w=min(1.,(23-distance)/10.,(10-reference)/6.,(60-speed)/20.)
    return w*np.clip(.31*(average-recent),-.85,.85)


# 多帧确认球在目标附近且位移很小时，记住球位和舵角供静止保持使用。
def rest_lock(old, samples, speed, angles, level, target=CENTER):
    stamp, pos = samples[-1]
    distance = np.linalg.norm(pos-target)
    if old is not None:
        if distance < 6.5 and speed < 12 and np.linalg.norm(pos-old[0]) < 1.8:
            return old
        return None
    if distance > 5.5 or speed > 4.5 or np.max(abs(np.asarray(angles)-level)) > 3.5:
        return None
    recent = [(t,p) for t,p in samples if stamp-t <= .41]
    if len(recent)<5 or stamp-recent[0][0]<.26:
        return None
    p = np.array([v for _,v in recent])
    if np.linalg.norm(np.ptp(p,axis=0))>1.6:
        return None
    return p.mean(axis=0), np.array(angles)


# 根据持续的位置偏差积累有上限的舵角补偿，返回累计值和本帧实际用的部分。
def point_load_compensation(bias, ball, target, velocity, frame_dt):
    """球靠近目标且速度低时才主要累加，精确定点在前半段计算并返回。"""
    if PRECISE_POINT:
        error = target - ball
        distance = np.linalg.norm(error)
        speed = np.linalg.norm(velocity)
        proximity = np.clip((75.-distance)/40., 0., 1.)
        learn = np.clip((40.-speed)/24., 0., 1.) * np.clip((45.-distance)/15., 0., 1.)
        # 球已经在允许误差内停稳时，暂停继续累加。
        pause = np.clip((5.-distance)/.8, 0., 1.) * np.clip((6.-speed)/3., 0., 1.)
        rate = np.clip(POINT_I_RATE * (POINT_AXES @ error), -.65, .65)
        if ADAPT:
            # 用速度估计球接下来会到哪。已经在靠近时提前收力，停住仍偏时再补。
            projected = error - .48*velocity
            adapt_weight = ADAPT*np.clip((29-distance)/14,0,1)
            local_rate = np.clip(.095*(POINT_AXES @ projected),-1.,1.)
            rate += adapt_weight*(local_rate-rate)
        if QUIET and distance<=5 and speed<7:
            pause=1.
        bias = np.clip(bias + frame_dt * learn * (1.-pause) * rate, -4.5, 4.5)
        return bias, proximity * bias
    radius = np.linalg.norm(target - CENTER)
    if radius < 1 and not CENTER_BIAS:
        return np.zeros(2), np.zeros(2)
    offset = ball - target
    # 局部偏置只在目标附近生效，离开目标区域后逐渐减小。
    reach = max(radius, CENTER_BIAS_RANGE_MM) if CENTER_BIAS else radius
    proximity = np.clip(2 - np.linalg.norm(offset) / min(35.0, reach / 2), 0, 1)
    axis_error = POINT_AXES @ -offset
    signed_error = np.sign(axis_error) * np.maximum(0.0, np.abs(axis_error) - 1.0)
    slow = np.clip((65 - np.linalg.norm(velocity)) / 40, 0, 1)
    rate = np.clip(.025 * signed_error, -.5, .5)
    fraction = min(1.0, radius / 65)
    if CENTER_BIAS:
        fraction = max(CENTER_BIAS_LIMIT_FRACTION, fraction)
    limit = POINT_LOAD_LIMIT * fraction
    if CORNER_HOLD and target[0] < CENTER[0] and target[1] > CENTER[1]:
        limit[0] += corner_weight(target)
    delta = proximity * slow * rate * frame_dt
    if RETURN_REST:
        delta *= rest_gain(ball, target, velocity)
    if RETURN_LEAD:
        # 球开始回滚时，每帧卸掉一点沿滚动方向的偏置，避免舵角突然回到水平位。
        extent = np.abs(target - CENTER) if RIM_GUARD else target - CENTER
        zone = np.clip((min(extent) - 30.) / 20., 0., 1.)
        excess = bias
        if RIGHT_BALANCE:
            weight, equilibrium = right_equilibrium(target)
            # 只卸掉超出实测保持舵角的那部分偏置。
            excess = bias - weight * equilibrium
            delta *= 1 - .45 * weight
        home = home_weight(target)
        if home > 0:
            # 回中时的大误差会随滚动消失，因此球速较高时减缓累加。
            # 已存偏置还在推球时，把多余的偏置逐渐卸掉。
            delta *= 1 - home * .85 * np.clip((np.linalg.norm(velocity)-4.)/12., 0, 1)
            zone = max(zone, home)
            excess = bias - home * HOME_TILT
        vertical = (point_response[1] @ excess) / (point_response[1] @ VERTICAL_PAIR)
        if zone > 0 and vertical * velocity[1] > 0:
            release = min(1.6, RETURN_LEAD_GAIN * max(abs(velocity[1]) - 4., 0.))
            amount = min(abs(vertical), frame_dt * zone * proximity * release)
            delta -= np.sign(vertical) * amount * VERTICAL_PAIR
        if RETURN_XY and zone > 0:
            horizontal = (point_response[0] @ excess) / (point_response[0] @ HORIZONTAL_PAIR)
            if horizontal * velocity[0] > 0:
                release = min(1.2, RETURN_X_GAIN * max(abs(velocity[0]) - 4., 0.))
                amount = min(abs(horizontal), frame_dt * zone * proximity * release)
                delta -= np.sign(horizontal) * amount * HORIZONTAL_PAIR
    bias = np.clip(bias + delta, -limit, limit)
    applied = proximity * bias
    return bias, applied


# 从剩余距离算期望滚动速度，临近目标时留出响应和制动所需的距离。
def point_velocity_reference(offset, kp, kd):
    offset = np.asarray(offset)
    distance = np.linalg.norm(offset)
    # 先扣掉反馈生效前仍会滚过的距离，再按预计减速度计算允许球速。
    delay_speed = POINT_BRAKING_ACCEL * POINT_RESPONSE_TIME
    braking_speed = np.sqrt(delay_speed**2 + 2 * POINT_BRAKING_ACCEL * distance) - delay_speed
    maximum = min(POINT_MAX_ROLL_SPEED, braking_speed)
    return offset * min(kp / max(kd, .15), maximum / max(distance, 1e-6))






# 长距离换点时，按目标区域取一组经验舵角作为补偿初值，供后续逐帧更新。
def point_seed(target, ball=None):
    if RETURN_SEED and RETURN_LEAD and ball is not None and np.linalg.norm(ball - target) >= 70:
        home = home_weight(target)
        if home > 0:
            return home * HOME_TILT
        if RIGHT_BALANCE:
            weight, equilibrium = right_equilibrium(target)
            if weight > 0:
                return weight * equilibrium
        if RIM_GUARD:
            offset = target - CENTER
            quadrant = tuple(np.sign(offset))
            if quadrant in QUADRANT_SEEDS:
                weight = np.clip((25 - np.linalg.norm(np.abs(offset) - 68.)) / 15, 0, 1)
                return weight * np.asarray(QUADRANT_SEEDS[quadrant])
        # 这组偏置只在对应目标区域内使用，超出范围后权重为零。
        weight = np.clip((25 - np.linalg.norm(target - CENTER - [68., 68.])) / 15, 0, 1)
        return weight * RETURN_START
    return np.zeros(2)






# 球越过目标且靠近右下边时，计算还需增加多少向板内的纵向推力。
def lower_guard_pull(ball, target, velocity, drive, braking):
    """输出附加舵角的大小，由调用处按两轴比例施加。"""
    x, y = ball - CENTER
    vy = velocity[1]
    ahead = y + min(20., .25 * max(vy, 0.))
    if x <= 10 or ahead <= 90 or ball[1] <= target[1] or vy <= -25:
        return 0.
    weight = (min(1., (x - 10) / 25) * min(1., (ahead - 90) / 25)
              * min(1., (ball[1] - target[1]) / 12) * min(1., 1 + vy / 25))
    # 先扣掉位置项已经给出的向内推力，保留原来的速度制动。
    inward = -(point_response[1] @ drive) / (point_response[1] @ VERTICAL_PAIR)
    need = max(0., LOWER_GUARD_MAX * weight - max(0., inward))
    # 两轴用同一比例缩放。加上速度项后也要给两只舵机留够余量。
    room = POINT_ANGLE_LIMIT + np.minimum(np.sign(VERTICAL_PAIR) * drive,
                                         np.sign(VERTICAL_PAIR) * (drive + braking))
    return max(0., min(need, np.min(room / np.abs(VERTICAL_PAIR))))


# 预测球刹停后离板边还有多远，按风险给两轴补上需要的向内舵角。
def rim_adjustment(ball, velocity, drive, braking):
    """位置项已经在向内推时，只补它不足的部分。"""
    direction = np.sign(ball - (BOARD - 1) / 2)
    clearance = np.minimum(ball, BOARD - 1 - ball)
    outward = direction * velocity
    speed = np.maximum(outward, 0.)
    travel = np.minimum(60., POINT_RESPONSE_TIME * speed + speed**2 / (2 * POINT_BRAKING_ACCEL))
    margin = 45.
    if EARLY_BOTTOM and direction[1] > 0:
        # 球速低、离下边还远时，减弱提前介入的程度。
        weight = np.clip(max(speed[1] / 20., (45. - clearance[1]) / 5.), 0., 1.)
        margin = np.array([45., 45. + weight * (BOTTOM_RIM_START - 45.)])
    risk = np.clip((margin - clearance + travel) / 25., 0., 1.)
    risk *= np.clip(1. + outward / 25., 0., 1.)
    if not risk.any():
        return np.zeros(2)
    pairs = np.column_stack((HORIZONTAL_PAIR, VERTICAL_PAIR))
    current = -direction * (point_response @ drive) / np.diag(point_response @ pairs)
    # 按风险逐渐提高保护力度，减轻推力从向外转为向内时的突变。
    minimum = 3.5 * risk
    if BOTTOM_RECOVERY and direction[1] > 0:
        close = np.clip((45. - clearance[1]) / 15., 0., 1.)
        minimum[1] += (BOTTOM_PULL_MAX - 3.5) * close * risk[1]
    need = np.maximum(0., minimum - np.maximum(current, 0.) - risk * np.minimum(current, 0.))
    extra = pairs @ (-direction * need)
    # 两轴一起缩放，保证只给位置项或同时加速度制动时都满足舵角限幅。
    sign = np.sign(extra)
    room = POINT_ANGLE_LIMIT - np.maximum(sign * drive, sign * (drive + braking))
    scale = min(1., float(np.min(np.maximum(room, 0.) / np.maximum(abs(extra), 1e-12))))
    return scale * extra


# 把板面上的球位、目标和球速换成固件使用的参考量，返回可直接发送的串口帧。
def target_packet(ball, target, velocity, frame_dt, level, kp, kd, *, entering=False, point_trim=None,
                  guard_log=None, last_pose=None, rest_pose=None):
    # 先把 X、Y 位置和速度投到两只舵机的作用方向，再从毫米换算为厘米。
    axes = POINT_AXES if point_trim is not None else AXES
    measured = axes @ (ball - CENTER) / 10
    offset = target - ball
    error = np.clip(axes @ offset / 10, -5, 5)
    speed = axes @ velocity / 10
    position_drive = error * kp
    smoothing = .78
    if point_trim is not None:
        kd = float(np.clip(kd, 0, POINT_MAX_KD))
        if PRECISE_POINT and kp > 0:
            kp *= POINT_P_SCALE
            speed *= POINT_D_SCALE
            slow = np.clip((32.-np.linalg.norm(velocity))/16.,0,1)
            close = np.clip((30.-np.linalg.norm(offset))/15.,0,1)
            speed *= 1. + (NEAR_D-1.)*slow*close
        reference_speed = axes @ point_velocity_reference(offset, kp, kd) / 10
        # 只对正在朝目标靠近的轴，按预计还会滚过的距离提前收力。
        # 精确定点看前方 35 毫秒，旧分支看 160 毫秒。边缘制动传入的 P 为零。
        near = np.clip((35.0 - np.linalg.norm(offset)) / 20.0, 0.0, 1.0)
        axis_error = axes @ offset
        lookahead = .035 if PRECISE_POINT else .16
        advance = np.minimum(np.abs(axis_error), lookahead * np.maximum(0.0, np.sign(axis_error) * (10 * speed)))
        reference_speed -= near * np.sign(axis_error) * np.minimum(
            np.abs(reference_speed), kp / max(kd, .15) * advance / 10)
        # 离目标超过 15 mm 时，给落后于参考速度的轴额外推力。
        # 靠近目标或球速追上后逐渐撤掉这份推力。此处速度单位为 cm/s。
        far_weight = np.clip((np.linalg.norm(offset) - 15.0) / 35.0, 0, 1)
        toward = np.maximum(0, np.sign(reference_speed) * speed)
        shortfall = np.maximum(0, np.abs(reference_speed) - toward)
        extra_drive = EXTRA_SCALE * far_weight * np.sign(reference_speed) * np.minimum(.70 * shortfall, 2.8)
        if PRECISE_POINT and kp > 0 and FINE_GAIN:
            # 给接近目标且滚得慢的球少量推力，抵消静摩擦。
            # 已在滚动、离目标较远或误差趋近于零时逐渐减弱。
            lead_error = axes @ (offset - .085 * velocity)
            factor = close * slow * min(1.,np.linalg.norm(offset)/3.)
            extra_drive += factor * FINE_GAIN * np.tanh(lead_error/5.)
        position_drive = np.clip(max(kd, .15) * reference_speed + point_trim + extra_drive,
                                 -POINT_ANGLE_LIMIT, POINT_ANGLE_LIMIT)
        # 按 D 的上限预留制动所需的舵角余量。
        # 滑块刚改动时，STM32 有一轮仍可能用到上一帧的增益。
        braking = np.clip(-POINT_MAX_KD * speed,
                          -POINT_ANGLE_LIMIT - position_drive, POINT_ANGLE_LIMIT - position_drive)
        if LOWER_GUARD:
            pull = lower_guard_pull(ball, target, velocity, position_drive, braking)
            if pull > 0:
                position_drive -= pull * VERTICAL_PAIR
            if guard_log is not None:
                guard_log[0] = pull
        if RIM_GUARD:
            rim = rim_adjustment(ball, velocity, position_drive, braking)
            position_drive += rim
            if guard_log is not None:
                guard_log[1:3] = rim.tolist()
        speed = -braking / POINT_MAX_KD
        if rest_pose is not None and kp>0 and not entering and np.linalg.norm(offset)<6.5 and not routes.hazard(ball-CENTER,velocity):
            position_drive = np.clip(rest_pose-level,-3.5,3.5)
            speed = np.zeros(2)
            last_pose = None
        if PRECISE_POINT and kp>0 and QUIET and last_pose is not None and not entering:
            # 预测球还会留在目标附近时，让舵角接近上一次输出，减小抖动。
            # 预测球会离开时，逐渐恢复正常的位置项和速度制动。
            edge = max(np.linalg.norm(offset),np.linalg.norm(offset-.20*velocity))
            w = QUIET*np.clip((7.5-edge)/3,0,1)*np.clip((15-np.linalg.norm(velocity))/9,0,1)
            if w>0:
                old=np.clip(np.asarray(last_pose)-level,-POINT_ANGLE_LIMIT,POINT_ANGLE_LIMIT)
                position_drive=(1-w)*position_drive+w*old
                speed *= 1-w
        smoothing = .22 if PRECISE_POINT else .55
        if kp>0 and DRAW_CFG.get("rolling") and not QUIET:
            smoothing=DRAW_CFG.get("filter",.22)
    else:
        speed = np.clip(speed, -6.0, 6.0)
    # 固件的 PWM 零位是固定的。把台架实测水平角折算进参考位置，
    # 交给 STM32 计算位置项和速度项，再由 STM32 输出 PWM。
    reference = measured + (position_drive + np.asarray(level)) / FIRMWARE_KP
    payload = bytearray(97)
    struct.pack_into('<5f', payload, 0, .04, *reference, *speed)
    payload[36] = 3  # 自动控制模式，其余模式字段保留为 PID 和定点。
    struct.pack_into('<2f', payload, 48, *measured)
    # 沿用原固件的字段约定，PID 模式的 Y 轴增益从 PV 字段读入。
    struct.pack_into('<6f', payload, 56, FIRMWARE_KP[0], 0.0, kd, FIRMWARE_KP[1], kd,
                     0.0 if entering else smoothing)
    struct.pack_into('<f', payload, 92, frame_dt)
    payload[96] = 1
    # 在 97 字节有效载荷前加 AA 55 帧头，末尾加有效载荷的逐字节异或校验。
    return b'\xaa\x55' + payload + bytes((reduce(xor, payload, 0),))


# 按面积、圆度和与上一帧球位的距离筛选轮廓，返回最符合条件的球心。
def contour_center(mask, minimum, maximum, circularity, previous=None, expected_area=None,
                   *, max_distance=None, solid_outline=False):
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    for contour in contours:
        area = cv2.contourArea(contour)
        if not minimum <= area <= maximum:
            continue
        outline = contour
        outline_area = area
        if solid_outline:
            # 球上的标记可能让白色区域有缺口，用凸包估计外轮廓。
            outline = cv2.convexHull(contour)
            outline_area = cv2.contourArea(outline)
            if area < .90 * outline_area:
                continue
        length = cv2.arcLength(outline, True)
        if length == 0 or 4 * np.pi * outline_area / length**2 < circularity:
            continue
        moment = cv2.moments(outline)
        point = np.array((moment['m10'], moment['m01'])) / moment['m00']
        distance = np.linalg.norm(point - previous) if previous is not None else 0.0
        if max_distance is not None and distance > max_distance:
            continue
        score = abs(np.log(area / expected_area)) * 35 if expected_area else 0.0
        candidates.append((distance + score, point))
    return min(candidates, key=lambda candidate: candidate[0])[1] if candidates else None


RECOVERED = 0

# 在拉正后的台面图里找白球，必要时在上一帧球位附近换阈值重试。
def track(warped, previous=None, *, recover_white=False):
    global RECOVERED
    hsv = cv2.cvtColor(warped, cv2.COLOR_BGR2HSV)
    white = cv2.inRange(hsv, (0, 0, 157), (179, 105, 255))
    white[:12] = white[-12:] = white[:, :12] = white[:, -12:] = 0
    kernel = np.ones((3, 3), dtype=np.uint8)
    white = cv2.morphologyEx(white, cv2.MORPH_OPEN, kernel)
    white = cv2.morphologyEx(white, cv2.MORPH_CLOSE, kernel)
    # 评分前先排除离上一帧球位太远的轮廓，避免把反光选成球。
    ball = contour_center(white, MIN_WHITE_BALL_AREA, 2550, .86 if recover_white else .69,
                          previous, 1250, max_distance=45, solid_outline=recover_white)
    if ball is None and recover_white and previous is not None:
        # 白球可能和台面反光连成一块。提高亮度阈值后，要求在最近球位附近
        # 找到位置一致的圆形轮廓，才接受为重新识别到的球。
        prev=None
        for value in (182,202,221,237):
            bright=cv2.inRange(hsv,(0,0,value),(179,85,255))
            bright=cv2.morphologyEx(bright,cv2.MORPH_OPEN,kernel)
            center=contour_center(bright,180,550,.86,previous,310,
                                  max_distance=12,solid_outline=True)
            if center is not None and prev is not None and np.linalg.norm(center-prev)<1.8:
                ball=prev
                RECOVERED+=1
                break
            prev=center
    if ball is None and recover_white and previous is not None:
        # 有些区域的球看起来更暗。降低亮度门槛，但只在上一帧球位附近找。
        dim_white = cv2.inRange(hsv, (0, 0, 125), (179, 105, 255))
        dim_white[:12] = dim_white[-12:] = dim_white[:, :12] = dim_white[:, -12:] = 0
        dim_white = cv2.morphologyEx(dim_white, cv2.MORPH_OPEN, kernel)
        ball = contour_center(dim_white, MIN_WHITE_BALL_AREA, 2000, .88, previous, 1250,
                              max_distance=16, solid_outline=True)
    return ball


# 用后台线程读指定的 USB 摄像头，把最新有效画面交给控制循环。
class Camera:
    # 准备最新画面和停止信号，随后启动取图线程。
    def __init__(self):
        self.latest = None
        self.message = '正在连接外接摄像头…'
        self.stop = Event()
        Thread(target=self.capture, daemon=True).start()

    # 打开外接摄像头，把读取时刻与图像一起写入 latest，退出时释放摄像头。
    def capture(self):
        while not self.stop.is_set():
            try:
                self.capture_once()
            except (cv2.error, OSError) as error:
                self.message = f'摄像头重连中：{error}'
            self.stop.wait(1)

    def capture_once(self):
        entries = [camera for camera in enumerate_cameras(cv2.CAP_DSHOW)
                   if (camera.vid, camera.pid) == (0x0C45, 0x6368)]
        if len(entries) != 1:
            self.message = '等待外接 USB 摄像头，正在自动重试'
            return
        cap = cv2.VideoCapture(entries[0].index, cv2.CAP_DSHOW)
        try:
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
            cap.set(cv2.CAP_PROP_FPS, 30)
            # DirectShow 设置分辨率或帧率时可能重新选择 YUY2，因此最后指定 MJPG。
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            last_good = monotonic()
            while not self.stop.is_set():
                okay, frame = cap.read()
                if okay and frame is not None and frame.max() > 8:
                    last_good = monotonic()
                    self.latest = (last_good, frame)
                elif monotonic() - last_good > 5:
                    self.message = '外接摄像头暂无图像，正在重新打开'
                    return
                else:
                    sleep(.025)
        finally:
            cap.release()


# 管理一场演示中的相机、串口、目标、跟踪状态与日志。
class Demo:
    stroke_mode = False

    # 创建一次演示的状态，连接设备，并安排第一轮 tick()。
    def __init__(self, root):
        self.root = root
        self.root.title('板球控制台 · SeniorX52 复现')
        self.root.geometry('1200x760')
        self.root.minsize(960, 650)
        self.root.configure(background=BG)
        self.camera = Camera()
        self.link = None
        self.active = False
        self.point_armed = False
        self.point_reacquiring = False
        self.point_holding = False
        self.edge_braking = False
        self.last_reply_at = 0.0
        self.last_frame = 0.0
        self.started = 0.0
        self.last_seen = 0.0
        self.last_velocity_at = 0.0
        self.last_tracked_ball = None
        self.ball = self.setpoint = None
        self.velocity = np.zeros(2)
        self.point_trim = np.zeros(2)
        self.point_load_bias = np.zeros(2)
        self.goal = CENTER.copy()
        self.corners = PREVIEW_CORNERS.copy()
        self.picking = None
        self.path = []
        self.measurements = deque(maxlen=12)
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

    # 创建桌面预览、状态提示和操作控件，把鼠标及按钮事件接到相应方法。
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
        self.view.bind('<ButtonPress-1>',self.click)
        self.view.bind('<B1-Motion>',self.drag)
        
        side = ttk.Frame(body, padding=(12, 12))
        side.grid(row=0, column=1, rowspan=2, sticky='ns')
        side.columnconfigure((0, 1), weight=1)

        # 把一个控件放到侧栏指定行，占满两列。
        def span(widget, row):
            widget.grid(row=row, column=0, columnspan=2, sticky='ew', pady=4)

        span(ttk.Label(side, text='STM32 自动控制', font=('Microsoft YaHei UI', 13, 'bold')), 0)
        span(ttk.Label(side, text='选择目标', padding=(0, 5)), 1)
        select = ttk.Combobox(side, textvariable=self.mode, values=(PATH,),
                              state='readonly', width=22)
        span(select, 2)
        select.configure(state='disabled')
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
        span(ttk.Label(side, text='绿圈为球　橙十字为目标\n联测结束后保持板心，收球后停止',
                       wraplength=235, padding=(0, 8)), 16)
        self.plot = tk.Canvas(body, height=122, background=LIGHT, highlightthickness=0)
        self.plot.grid(row=1, column=0, sticky='ew', padx=(0, 12), pady=(8, 0))
        self.overlay = None
        self.preview_image = None
        self.display_rect = None

    # 按设备编号找唯一的 CH340，尝试以 921600 波特率打开串口。
    def connect(self):
        ports = [port.device for port in comports() if (port.vid, port.pid) == (0x1A86, 0x7523)]
        if len(ports) != 1:
            return False
        try:
            self.link = serial.Serial(ports[0], 921600, timeout=0, write_timeout=.12)
            return True
        except serial.SerialException:
            return False

    # 发送给定的自动控制帧。没传帧时，改发当前水平舵角的手动指令。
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

    # 退出自动控球，清空保护和补偿状态，再发一条水平舵角指令。
    def park(self, message):
        self.active = False
        self.point_armed = False
        self.point_reacquiring = False
        self.point_holding = False
        self.edge_braking = False
        self.entering = True
        self.point_trim.fill(0)
        self.point_load_bias.fill(0)
        self.start_button.state(['!disabled'])
        if self.send():
            self.status.set(message)
            return True
        return False

    # 校验输入框里的两轴水平舵角，更新本次运行的水平位并发送指令。
    def apply_level(self):
        try:
            candidate = (float(self.x.get()), float(self.y.get()))
        except ValueError:
            self.status.set('请填两个数字作为水平舵角')
            return
        if not (-32 <= candidate[0] <= 32 and -24 <= candidate[1] <= 24):
            self.status.set('水平角范围：X 为 ±32°，Y 为 ±24°')
            return
        self.level = candidate
        self.park(f'已发送手动水平角  X {candidate[0]:g}°  Y {candidate[1]:g}°')

    # 检查标定和球位，按模式进入待命或直接开始自动控球。
    def start(self):
        now = monotonic()
        if self.picking is not None:
            self.status.set('请先完成板面四角标定')
            return
        if self.mode.get() == POINT or (self.stroke_mode and self.mode.get() == PATH):
            if self.send():
                self.point_armed = True
                self.start_button.state(['disabled'])
                self.status.set('定点待命 · 球进入板面后自动接管')
            return
        if self.ball is None or now - self.last_seen > .20:
            self.status.set('先确认四角，并让预览稳定圈住板上的白球')
            return
        if np.linalg.norm(self.ball - CENTER) > 92:
            self.status.set('请先把球放回板中心附近')
            return
        if self.mode.get() == PATH and len(self.path) < 2:
            self.status.set('在板面上按住鼠标画一条线，再启动')
            return
        if not self.send():
            return
        self.begin_control(now)

    # 记录开始时间，准备路线计时器、目标和初始补偿。
    def begin_control(self, now):
        self.carry_level=False
        self.rest=None
        self.started = self.phase_start = now
        self.stroke_trace = []
        self.redrawn = False
        self.path_clock = draw_path.Clock()
        self.pending_tilts=[]
        self.rest_history=[]
        self.last_reply_at = now
        self.active = True
        self.point_armed = False
        self.point_reacquiring = False
        self.point_holding = False
        self.edge_braking = False
        self.setpoint = (self.goal if self.mode.get() == POINT else self.ball).copy()
        self.entering = True
        self.point_trim.fill(0)
        self.point_load_bias[:] = point_seed(self.setpoint, self.ball)
        self.start_button.state(['disabled'])
        self.status.set('自动运行中 · STM32 计算舵角')

    # 进入四角标定模式，下一次鼠标点击从左上角开始记录。
    def pick_corners(self):
        if self.active or self.point_armed:
            self.park('已回平')
        self.picking = []
        self.status.set('按顺序点板的左上、右上、右下、左下')

    # 把鼠标点击换成画面比例，再按当前状态收集四角、选目标或起笔。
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
            self.last_tracked_ball = None
            self.status.set('四角已更新 · 请看预览是否圈住白球')
            return
        if self.mode.get() == PATH:
            if self.point_armed or (self.active and self.filming):
                return
            self.path.clear()
            self.redrawn = True
        self.set_clicked_target(fraction)

    # 拖动时把鼠标位置转换为画面比例，并交给 set_clicked_target() 记录笔迹。
    def drag(self, event):
        if self.mode.get() == PATH and not self.point_armed and not (self.active and self.filming) and self.picking is None and self.display_rect is not None:
            l, t, w, h = self.display_rect
            self.set_clicked_target(((event.x - l) / w, (event.y - t) / h))

    # 把画面中的输入点映射到板面坐标，更新定点目标或追加一个手绘点。
    def set_clicked_target(self, fraction):
        if not hasattr(self, 'warp'):
            return
        point = camera_to_board([np.asarray(fraction) * self.frame_size], self.warp)[0]
        if np.any(point < 0) or np.any(point >= BOARD):
            return
        if self.mode.get() == POINT:
            if not point_inside_board(point):
                self.status.set('目标太贴近板边 · 请在板边约 12 mm 内侧选点')
                return
            self.goal = point
            if self.active:
                self.setpoint = point.copy()
            self.point_holding = False
            self.point_trim.fill(0)
            self.point_load_bias[:] = point_seed(point, self.ball)
        elif self.mode.get() == PATH:
            offset = point - CENTER
            point = CENTER + offset * min(1, 88 / max(np.linalg.norm(offset), 1))
            if not self.path or np.linalg.norm(self.path[-1] - point) > 3:
                self.path.append(point)

    # 运行中切换模式时先回平，待机时提示新模式的操作方式。
    def change_mode(self, _event):
        if self.active or self.point_armed:
            self.park('已回平 · 选好新目标后再启动')
        else:
            instructions = {POINT: '点板面选目标，或使用默认中心',
                            PATH: '在板面上按住鼠标拖出路线'}
            self.status.set(instructions[self.mode.get()])

    # 返回此刻的目标位置。沿路线时按路线进度取点，点选中止后返回板心。
    def trajectory(self, elapsed):
        if DRAW_CFG.get('stage')=='click' and (self.session or {}).get('abort'):
            return CENTER.copy()
        mode = self.mode.get()
        if mode == PATH and self.stroke_mode:
            return CENTER + self.plan.at(elapsed)
        return self.goal

    # 处理一张新相机图像。stamp 是读到这张图像的单调时钟时间，单位为秒。
    def process(self, stamp, frame):
        # 拉正台面并识别球心。逆矩阵留到最后，把球和准星画回原图。
        frame_dt = np.clip(stamp - self.last_frame, .010, .12)
        self.last_frame = stamp
        self.frame_size = np.float32((frame.shape[1], frame.shape[0]))
        corners = self.corners * self.frame_size
        self.warp = cv2.getPerspectiveTransform(corners, BOARD_CORNERS)
        inverse = cv2.getPerspectiveTransform(BOARD_CORNERS, corners)
        warped = cv2.warpPerspective(frame, self.warp, (BOARD, BOARD))
        drawing = self.stroke_mode and self.mode.get() == PATH
        point_mode = self.mode.get() == POINT or drawing
        prior = self.last_tracked_ball if stamp - self.last_seen < .20 else None
        self.ball = track(warped, prior, recover_white=point_mode)
        if self.active and self.ball is None and prior is not None and not getattr(self,'loss_saved',False):
            self.loss_saved=True
            import threading
            # 在后台保存丢球那一帧，供事后检查反光和标定位置。
            def keep(board, key):
                cv2.imencode('.png',board)[1].tofile('results/lost-'+str(key)+'.png')
            threading.Thread(target=keep,args=(warped.copy(),int(stamp*1000)),daemon=True).start()
        if self.ball is not None:self.loss_saved=False
        if not self.active and not self.point_armed:
            # 待机时统计之前容易丢球的区域里识别是否连续。
            here=self.ball is not None and np.linalg.norm(self.ball-CENTER-[73,-20])<20
            self.right_frames=getattr(self,'right_frames',0)+int(here)
            self.right_run=getattr(self,'right_run',0)+1 if here else 0
            self.right_best=max(getattr(self,'right_best',0),self.right_run)
        # 更新球速。定点待命时，有球速估计且球进入有效区域才接管。
        trend = None
        sparse_fit = False
        if self.ball is None:
            if (point_mode and (self.active or self.point_armed)) or stamp - self.last_seen > .16:
                self.measurements.clear()
                self.velocity[:] = 0
        else:
            self.last_seen = stamp
            self.last_tracked_ball = self.ball
            self.measurements.append((stamp, self.ball))
            if point_mode:
                trend = estimate_point_velocity(self.measurements)
                if (trend is None and RIGHT_BALANCE and not BOTTOM_RECOVERY
                        and stamp - self.last_velocity_at > .25):
                    trend = estimate_point_velocity(self.measurements, allow_sparse=True)
                    sparse_fit = trend is not None
                if trend is not None:
                    self.last_velocity_at = stamp
                    self.velocity = trend
                    if self.point_armed and self.link is not None:
                        if point_inside_board(self.ball):
                            self.begin_control(stamp)
            elif len(self.measurements) >= 4:
                old_time, old_pos = self.measurements[-8 if len(self.measurements) >= 8 else 0]
                if stamp - old_time > .060:
                    self.velocity = self.velocity * .4 + .6 * (self.ball - old_pos) / (stamp - old_time)

        # 速度反馈太久没有更新时，退出自动控制并发回平指令。
        if (self.active and point_mode and (BOTTOM_RECOVERY or RIGHT_BALANCE)
                and stamp - self.last_velocity_at > .30):
            self.park('测速超过 0.30 秒未更新，已回平')
        if self.active:
            if drawing:
                # 更新路线进度并取此刻的准星。检测到路线风险时转入回中。
                self.path_clock.step(stamp-self.phase_start,
                                     None if self.ball is None else self.ball-CENTER, DRAW_CFG,self.plan)
                if self.ball is not None and routes.hazard(self.ball-CENTER,self.velocity) and not self.session.get("abort"):
                    self.session["abort"]=dict(reason="outside inner guard",u=self.path_clock.u)
                    self.path_clock.u=3.+DRAW_PERIOD
                    self.status.set("接近联测边界，取消路线并回中")
                self.goal = self.trajectory(self.path_clock.u)
                if DRAW_CFG:
                    draw_home(self.path_clock.u)
                self.setpoint = self.goal.copy()
            kp, kd = self.kp.get(), self.kd.get()
            inside = self.ball is not None and (
                point_inside_board(self.ball) if point_mode
                else np.linalg.norm(self.ball - CENTER) <= BALL_CONTROL_RADIUS
            )
            guard_log = ([0.] * (3 if RIM_GUARD else 1)) if LOWER_GUARD else None
            # 恢复追踪需要重新看到球，并且已经能估出有效球速。
            if self.point_reacquiring and inside and trend is not None:
                self.point_reacquiring = False
                self.point_load_bias[:] = point_seed(self.goal)
                self.status.set('已重新识别 · 继续追踪目标')
            # 优先处理丢球、越界和冲边，再进入正常的目标跟踪。
            if point_mode and (self.ball is None or self.point_reacquiring):
                if not self.point_reacquiring:
                    self.status.set('暂未识别到球 · 保持水平并重新识别')
                self.point_reacquiring = True
                self.point_load_bias.fill(0)
                self.point_holding = False
                self.edge_braking = False
                self.point_trim.fill(0)
                self.send()
                self.entering = True
            elif self.ball is None:
                self.point_holding = False
                self.edge_braking = False
                self.point_trim.fill(0)
                if stamp - self.last_seen > .25:
                    self.park('已回平 · 丢球，请重新放球再启动')
                else:
                    self.send()
                    self.entering = True
            elif not inside:
                self.park('已回平 · 球离开试验范围')
            elif point_mode and point_needs_edge_braking(self.ball, self.velocity, self.goal):
                # 暂时把 P 设为零，把舵机动作优先留给速度制动和边缘保护。
                if not self.edge_braking:
                    self.status.set('球正冲向边缘 · 制动中')
                self.point_holding = False
                self.point_trim.fill(0)
                self.send(packet=target_packet(self.ball, self.goal, self.velocity, frame_dt,
                                               self.level, 0, POINT_MAX_KD,
                                               entering=self.entering or not self.edge_braking,
                                               point_trim=self.point_trim, guard_log=guard_log))
                self.edge_braking = True
                self.point_load_bias.fill(0)
                self.entering = False
            else:
                # 正常跟踪时先判断球是否停稳，再算静止补偿或移动路线的前馈。
                holding = point_mode and point_can_hold(self.ball, self.goal, self.velocity, self.point_holding)
                if self.point_holding != holding or self.edge_braking:
                    self.status.set('目标附近 · 低速保持' if holding else '自动运行中 · STM32 计算舵角')
                if self.edge_braking and point_mode:
                    self.point_load_bias[:] = point_seed(self.goal)
                self.point_holding = holding
                lock = None
                if (drawing and point_mode and not self.entering and trend is not None
                        and stamp-self.last_reply_at<.15 and DRAW_CFG.get("hold_revision")=="rest2"
                        and (DRAW_CFG.get("stage")=="hold" or self.path_clock.u>2.2+DRAW_PERIOD)
                        and (DRAW_CFG.get('stage')=='click' or np.linalg.norm(self.setpoint-CENTER)<.01)):
                    lock = rest_lock(getattr(self,"rest",None), self.measurements,
                                     np.linalg.norm(self.velocity), self.angles, self.level,self.setpoint)
                self.rest = lock
                self.edge_braking = False
                if point_mode:
                    self.point_trim = update_point_trim(self.point_trim, self.ball, self.setpoint,
                                                        self.velocity, frame_dt)
                    if drawing and PRECISE_POINT:
                        elapsed = self.path_clock.u
                        rate=self.path_clock.rate
                        tangent = (self.trajectory(elapsed+.10) - self.trajectory(elapsed-.10)) / .20
                        local = DRAW_LEVEL_OFFSET + DRAW_TILT_MAP @ ((self.goal-CENTER)/30.)
                        # 用准星的计划速度估计维持滚动所需的推力。
                        # 反馈仍使用实测球速和当前目标。路线放慢时保留部分推力，防止球卡住。
                        rolling=rate if DRAW_CFG.get("signed") else 1.-DRAW_CFG.get("couple",.55)*(1.-rate)
                        if DRAW_CFG.get("signed"):
                            axis=tangent/max(6.,np.linalg.norm(tangent))
                            # 球超前且比准星还快时才减小这份推力。
                            # 球已在前方减速等准星时，避免再给一次制动。
                            ahead_mm=axis@(self.ball-self.goal)
                            excess=axis@(self.velocity-rate*tangent)
                            rolling*=1.-DRAW_CFG.get("coast",.12)*np.clip(ahead_mm/7.,0,1)*np.clip(excess/15.,0,1)
                        feed = FEED * rolling * kd * POINT_D_SCALE * (POINT_AXES @ tangent) / 10.
                        # 沿路线稍微落后时，少给一点沿切线追赶的力，优先把形状走对。
                        # 日志仍记当时的准星位置，速度制动仍按原强度计算。
                        fade = min(1.,max(0.,min(elapsed-2.,2+DRAW_PERIOD-elapsed)))
                        if fade and DRAW_CFG.get("normal"):
                            normal=np.array([-tangent[1],tangent[0]])/max(1.,np.linalg.norm(tangent))
                            side=np.clip(normal@(self.goal-self.ball),-12.,12.)
                            feed+=fade*DRAW_CFG["normal"]*(POINT_AXES@normal)*side
                        if fade and DRAW_CFG.get("relax"):
                            axis=tangent/max(1.,np.linalg.norm(tangent))
                            lag=np.clip(axis@(self.goal-self.ball),-14.,14.)
                            feed-=fade*DRAW_CFG['relax']*kp*POINT_P_SCALE*(POINT_AXES@axis)*lag/10.
                        ahead=elapsed+DRAW_CFG.get("lead",0.)*rate
                        accel=(self.trajectory(ahead+.10)+self.trajectory(ahead-.10)
                               -2*self.trajectory(ahead))/.01
                        feed+=ACCEL*np.clip(POINT_AXES @ accel * rate**2,-40.,40.)/40.
                        if (DRAW_CFG['stage']=='circle' and DRAW_CFG.get('predict',0.)
                                and fade and self.angles and stamp-self.last_reply_at<.15):
                            # 用近期和较长时间舵角的差估计额外扰动，
                            # 压掉短时波动，同时保留稳定坡度和转弯所需的推力。
                            pose=np.asarray(self.angles)-self.level-local-self.point_load_bias
                            pose-=ACCEL*np.clip(POINT_AXES@accel*rate**2,-40.,40.)/40.
                            self.pending_tilts.append((stamp, pose))
                            self.pending_tilts=[z for z in self.pending_tilts if stamp-z[0]<.48]
                            recent=np.mean([z[1] for z in self.pending_tilts if stamp-z[0]<.095],axis=0)
                            slow=np.mean([z[1] for z in self.pending_tilts],axis=0)
                            gain=min(.48,DRAW_CFG['predict']*4.)
                            feed-=fade*np.clip(gain*(recent-slow),-.72,.72)
                        if DRAW_CFG['stage']=='eight' and fade:
                            # 八字的分段实测补偿在相邻采样点间平滑过渡。
                            if DRAW_CFG.get('trim_knots'):
                                q=np.clip(16*(elapsed-2)/DRAW_PERIOD,0,16)
                                j=min(15,int(q))
                                w=(q-j)**2*(3.-2.*(q-j))
                                knots=DRAW_CFG['trim_knots']
                                feed+=fade*((1.-w)*np.asarray(knots[j])+w*np.asarray(knots[j+1]))
                            tau=DRAW_CFG.get('predict',0.)
                            if tau and self.angles and stamp-self.last_reply_at<.15:
                                pose=np.asarray(self.angles)-self.level-local-self.point_load_bias
                                self.pending_tilts.append((stamp, pose))
                                self.pending_tilts=[z for z in self.pending_tilts if stamp-z[0]<.12]
                                force=np.mean([z[1] for z in self.pending_tilts],axis=0)
                                dv=tau*(np.array([[-6.,-41.33],[34.9,-8.67]])@force
                                        -.5*self.velocity-accel*rate**2)
                                feed-=fade*np.clip(kd*POINT_D_SCALE*(POINT_AXES@dv)/10.,-.9,.9)
                        if self.angles is not None and stamp-self.last_reply_at<.15 and not lock:
                            feed+=settling_trim(self.rest_history,stamp,self.angles,
                                  np.linalg.norm(self.goal-self.ball),np.linalg.norm(self.velocity),
                                  np.linalg.norm(tangent))
                        else:
                            self.rest_history.clear()
                        self.point_trim = (1. if self.carry_level else np.clip(elapsed,0.,1.)) * (local + feed)
                        if self.carry_level and elapsed<3.:
                            z=elapsed/3.
                            self.point_trim+=self.carry_offset*(1.-z*z*(3.-2.*z))
                    self.point_load_bias, holding_tilt = point_load_compensation(
                        self.point_load_bias, self.ball, self.setpoint, self.velocity, 0. if lock else frame_dt)
                else:
                    desired = self.trajectory(stamp - self.phase_start)
                    offset = desired - self.setpoint
                    self.setpoint += offset * min(1, 25 * frame_dt / max(1.e-6, np.linalg.norm(offset)))
                # 用这一帧的球位、目标和速度生成报文，再发送给 STM32。
                self.send(packet=target_packet(self.ball, self.setpoint, self.velocity, frame_dt, self.level,
                                               kp, kd, entering=self.entering, guard_log=guard_log,
                                               point_trim=self.point_trim + holding_tilt if point_mode else None,
                                               last_pose=self.angles,rest_pose=lock[1] if lock else None))
                self.entering = False
            # CSV 以板心为原点，分别记录检测位置、控制目标、舵角回报和保护状态。
            logged_ball = self.ball - CENTER if self.ball is not None else ('', '')
            logged_target = self.setpoint - CENTER
            self.rows.append((round(stamp - self.started, 4), self.mode.get(), *logged_ball,
                              *logged_target, *(self.angles or ('', '')), self.ball is not None,
                              kp, kd, *self.point_trim, self.point_holding, self.edge_braking,
                              self.point_reacquiring, *self.point_load_bias)
                             + (tuple(guard_log) if LOWER_GUARD else ())
                             + ((*self.velocity, stamp-self.last_velocity_at if point_mode else '')
                                if RIGHT_BALANCE else ())
                             + ((sparse_fit,) if RIGHT_BALANCE and not BOTTOM_RECOVERY else ())
                             + ((self.path_clock.u,self.path_clock.rate) if self.stroke_mode else ()))

        # 在原始相机画面上叠加台面边界、规划路线、球的实测轨迹与准星。
        annotated = frame.copy()
        panel = getattr(self,'defense_panel',None)
        if panel is None and not self.active and not self.point_armed:
            spot=camera_to_board([CENTER+[73,-20]],inverse)[0].astype(int)
            cv2.circle(annotated,tuple(spot),43,(215,80,245),2,cv2.LINE_AA)
        cv2.polylines(annotated, [corners.astype(int)], True, (205, 215, 88), 2, cv2.LINE_AA)
        for index, vertex in enumerate(corners):
            cv2.circle(annotated, tuple(vertex.astype(int)), 6, (205, 215, 88), -1)
            cv2.putText(annotated, str(index + 1), tuple(vertex.astype(int) + (9, -8)),
                        cv2.FONT_HERSHEY_SIMPLEX, .75, (205, 215, 88), 2)
        if self.picking:
            for point in self.picking:
                cv2.circle(annotated, tuple((point * self.frame_size).astype(int)), 9, (40, 220, 255), -1)
        if (self.mode.get() == PATH and not (self.active and self.filming)
                and (panel is None or panel.selected=='u')):
            a=np.linspace(0,2*np.pi,91)
            radius=88 if panel is None else panel.draw_radius
            edge=CENTER+radius*np.stack((np.cos(a),np.sin(a)),axis=-1)
            cv2.polylines(annotated,[camera_to_board(edge,inverse).astype(int)],True,(135,135,135),1,cv2.LINE_AA)
        if self.mode.get() == PATH and len(self.path) >= 2:
            cv2.polylines(annotated, [camera_to_board(self.path, inverse).astype(int)], False,
                          (40, 180, 255), 3, cv2.LINE_AA)
        planned = self.setpoint if self.active and not point_mode else self.goal
        destination = camera_to_board([planned], inverse)[0]
        if drawing and self.active and DRAW_CFG.get('stage')=='click':
            corners=CENTER+np.array([[-80,-80],[80,-80],[80,80],[-80,80]])
            cv2.polylines(annotated,[camera_to_board(corners,inverse).astype(int)],True,(230,187,90),2,cv2.LINE_AA)
            spot=camera_to_board([CENTER+self.plan.p[-1]],inverse)[0].astype(int)
            cv2.circle(annotated,tuple(spot),20,(0,177,255),3,cv2.LINE_AA)
        if drawing and self.active and (self.filming or not self.redrawn):
            guide=CENTER+self.plan.guide[::2]
            cv2.polylines(annotated,[camera_to_board(guide,inverse).astype(int)],False,(215,185,115),2,cv2.LINE_AA)
            if self.active and self.ball is not None and self.plan.start<=self.path_clock.u<=self.plan.end:
                self.stroke_trace.append((stamp-self.phase_start,self.ball.copy()))
            trace=getattr(self,"stroke_trace",[])
            if self.active and len(trace)>1:
                times,points=zip(*trace)
                pixels=camera_to_board(np.asarray(points),inverse).astype(np.int32)
                parts=np.split(pixels,np.where(np.diff(times)>.12)[0]+1)
                cv2.polylines(annotated,parts,False,(85,245,145),3,cv2.LINE_AA)
        cv2.drawMarker(annotated, tuple(destination.astype(int)), (50, 180, 255), cv2.MARKER_CROSS, 31, 3)
        if self.ball is not None:
            pixel = camera_to_board([self.ball], inverse)[0]
            cv2.circle(annotated, tuple(pixel.astype(int)), 27, (105, 252, 102), 3, cv2.LINE_AA)
        self.display(annotated)

    # 等比例缩放并居中显示预览，同时记下鼠标点击换算所需的显示区域。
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

    # 更新桌面状态和小图，分别画 X、Y 轴最近的实测位置和目标位置。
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

    # 读取串口回报并检查设备超时，有新相机画面时调用 process()。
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
                self.point_armed = False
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
                    if not self.point_armed:
                        self.status.set('四项联测 · 板心放球，手离开后启动')
                    print(f'PREVIEW {frame.shape[1]}x{frame.shape[0]} STM32={self.link is not None}', flush=True)
                try:
                    self.process(stamp, frame)
                except (cv2.error, ValueError, tk.TclError) as error:
                    self.park(f'画面处理异常 · {error}')
                if len(self.measurements) >= 4 and not getattr(self, 'tracked_once', False):
                    self.tracked_once = True
                    print('WHITE BALL TRACKED in four frames', flush=True)
        elif not self.point_armed:
            self.status.set(self.camera.message)
        if now - getattr(self, 'plot_updated', 0) > .25:
            self.update_plot()
            self.plot_updated = now
        # 把下一次检查排入界面事件队列，等待期间还能响应按钮和鼠标。
        self.root.after(23, self.tick)

    # 把已记录的数据写为 CSV。仍在控球时先回平，再弹出保存窗口。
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

    # 结束演示，通知取图线程退出，关闭串口并销毁窗口。
    def close(self):
        if self.active:
            self.park('已回平')
        self.camera.stop.set()
        if self.link is not None:
            self.link.close()
        self.root.destroy()


# 直接运行本文件时启动基础桌面窗口，正式演示由 host/run.py 加载此模块。
if __name__ == '__main__':
    cv2.setLogLevel(0)
    window = tk.Tk()
    Demo(window)
    window.mainloop()
