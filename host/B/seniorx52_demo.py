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
DEFAULT_LEVEL = (-14.5, -11.0)
# Temporary starting corners from the current full-camera preview, in frame fractions.
PREVIEW_CORNERS = np.float32(((.201, .100), (.686, .057), (.708, .909), (.227, .940)))
CORNER_NAMES = ('左上', '右上', '右下', '左下')
BOARD_CORNERS = np.float32(((0, 0), (299, 0), (299, 299), (0, 299)))
# Project camera positions into the servo directions measured on the rig.
AXES = np.linalg.inv(RESPONSE)
AXES /= np.linalg.norm(AXES, axis=1, keepdims=True)
# In five small-ball trials the X servo also accelerated the ball leftward.
# Use the median fitted cross-axis response for point control (mm/s² per degree).
point_response = RESPONSE.copy()
point_response[0, 0] = -14.2
POINT_AXES = np.linalg.inv(point_response)
POINT_AXES /= np.linalg.norm(POINT_AXES, axis=1, keepdims=True)
FIRMWARE_KP = np.array((.60, .75755102))
POINT_ANGLE_LIMIT = 6.0  # Degrees relative to the measured level.
POINT_LOAD_LIMIT = np.array([3.0, 3.0])  # Servo X, Y. Override only for the B-X4 trial.
LOCAL_LOAD = False
QUIET_TRIM = False
SOFT_TRIM = False
CENTER_BIAS = False
LOWER_GUARD = False
RETURN_LEAD = False
RETURN_LEAD_GAIN = .045
RETURN_SEED = False
RETURN_XY = False
RETURN_REST = False
RIM_GUARD = False
EARLY_BOTTOM = False
BOTTOM_RECOVERY = False
BOTTOM_PULL_MAX = 5.5
BOTTOM_RIM_START = 65.0
BOTTOM_BRAKE_MARGIN = 45.0
RIGHT_BALANCE = False
HOME_RETURN = False
CORNER_HOLD = False
PRECISE_POINT = False
POINT_P_SCALE = 2.75
POINT_D_SCALE = 1.16
POINT_I_RATE = .034
EXTRA_SCALE = NEAR_D = 1.
FIT_SPAN = .085
FINE_GAIN = 0.
QUIET = 0.
ADAPT = 0.
# Fit to the two clockwise runs e8eff3c5 and cbdc9fd7 (servo degrees).
DRAW_LEVEL_OFFSET = np.array([-1.52, .38])
DRAW_R = 30.
DRAW_CFG = {}
DRAW_PERIOD = 24.
FEED = 1.
ACCEL = 0.
DRAW_TILT_MAP = np.array([[.46, -.36], [.31, .33]])
# Relative to level, estimated from returned angles in run 03f2c260.
CORNER_TILTS = {(-1, 1): (-3.45, .20), (-1, -1): (1.50, -1.80),
                (1, -1): (.45, .70)}
HOME_TILT = np.array([-.50, .30])
RIGHT_EQUILIBRIUM = {1: (-1.85, 1.40), -1: (.25, 1.25)}
# Local starting values in servo degrees, for this rig and the old white ball.
QUADRANT_SEEDS = {(-1, 1): (-1.0, -.05), (-1, -1): (0., -.75),
                  (1, -1): (.2, 1.1)}
RETURN_X_GAIN = .035
RETURN_START = np.array([-1.65, .60])
LOWER_GUARD_MAX = 3.5
CENTER_BIAS_RANGE_MM = 50.0
CENTER_BIAS_LIMIT_FRACTION = 0.5
APPROACH_BLEND = False
LATERAL_DRIVE = False
EARLY_Y_S = 0.0
RIGHT_BRAKE = False
BRAKE_THROUGH = False
RIGHT_SEED = np.zeros(2)
RIGHT_ONCE = False
RIGHT_GATED = False
RIGHT_FADE_S = 5.
RIGHT_TARGET = CENTER + [69.93606567382812, 63.03108215332031]
# Use the common scale for both servo commands to cancel horizontal
# acceleration in the measured response model before clipping.
VERTICAL_PAIR = np.linalg.solve(point_response, [0., 1.])
VERTICAL_PAIR /= np.max(np.abs(VERTICAL_PAIR))
HORIZONTAL_PAIR = np.linalg.solve(point_response, [1., 0.])
HORIZONTAL_PAIR /= np.max(np.abs(HORIZONTAL_PAIR))
LOCAL_TARGET = CENTER + [-70.0, 63.0]
LOCAL_SEED = np.array([-2.4, -0.5])  # Trial estimate from mean returned commands, not measured tilt.


def local_weight(target):
    if not LOCAL_LOAD:
        return 0.0
    return float(np.clip((35 - np.linalg.norm(target - LOCAL_TARGET)) / 25, 0, 1))


POINT_NEAR_TRIM_LIMIT = 3.6
POINT_FAR_TRIM_LIMIT = 5.2
POINT_TRIM_DEADBAND = .8  # mm projected onto each servo axis.
POINT_MAX_KD = .55
POINT_MAX_ROLL_SPEED = 45.0  # mm/s
POINT_BRAKING_ACCEL = 90.0  # mm/s², conservative estimate from the rig
POINT_RESPONSE_TIME = .24  # seconds, including camera and plate response
BALL_CONTROL_RADIUS = 118  # mm
POINT_BOARD_MARGIN = 12  # mm from any calibrated edge of the plate
POINT_BRAKE_MARGIN = 30  # mm from the predicted position to an approaching edge
POINT_HOLD_RADIUS = 5  # mm from the selected point
POINT_HOLD_SPEED = 15  # mm/s
MIN_WHITE_BALL_AREA = 240  # pixels squared after warping the board to 300 × 300
POINT, CIRCLE, EIGHT, PATH, LASER = ('定点', '圆', '八字', '手绘', '激光')
CSV_FIELDS = ('time_s', 'mode', 'ball_x_mm', 'ball_y_mm', 'target_x_mm', 'target_y_mm',
              'servo_x_deg', 'servo_y_deg', 'detected', 'kp', 'kd', 'trim_x_deg', 'trim_y_deg',
              'point_holding', 'edge_braking', 'point_reacquiring', 'load_bias_x_deg', 'load_bias_y_deg')
BG, DARK, LIGHT = '#f0f3f4', '#10242c', '#ffffff'


def camera_to_board(points, matrix):
    return cv2.perspectiveTransform(np.float32(points).reshape(-1, 1, 2), matrix).reshape(-1, 2)


def point_approach_fraction(ball, target):
    distance = np.linalg.norm(target - ball)
    return float(np.clip((distance - 3) / 25, 0, 1))


def point_can_hold(ball, goal, velocity, holding):
    offset = ball - goal
    radius = POINT_HOLD_RADIUS + (1 if holding else 0)
    return (np.linalg.norm(velocity) <= POINT_HOLD_SPEED
            and np.linalg.norm(offset) <= radius
            and np.linalg.norm(offset + .15 * velocity) <= radius)


def point_inside_board(position):
    return np.all(position >= POINT_BOARD_MARGIN) and np.all(position <= BOARD - 1 - POINT_BOARD_MARGIN)


def point_needs_edge_braking(ball, velocity, target=None):
    predicted = ball + .25 * velocity
    recover = (BOTTOM_RECOVERY and target is not None and
               ball[1] - target[1] > 25 and velocity[1] <= 5)
    if EARLY_BOTTOM and not recover and velocity[1] > -25:
        # Keep braking through small velocity reversals near the lower edge.
        if BOARD - 1 - max(ball[1], predicted[1]) < BOTTOM_BRAKE_MARGIN:
            return True
    toward_low_edge = (velocity < 0) & (predicted < POINT_BRAKE_MARGIN)
    toward_high_edge = (velocity > 0) & (predicted > BOARD - 1 - POINT_BRAKE_MARGIN)
    if recover:
        # Let the inward target drive resume while rim_adjustment stays active.
        toward_high_edge[1] = False
    return np.any(toward_low_edge | toward_high_edge)


def estimate_point_velocity(measurements, *, allow_sparse=False):
    """Fit a short position trend instead of taking a difference between two frames."""
    end = measurements[-1][0]
    if PRECISE_POINT:
        # Shorten the delay in derivative feedback at the rig's 12–20 fps.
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
        # On slower cameras four samples may never fit inside 180 ms.
        # Use the shortest recent span with at least three usable samples.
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


def rest_gain(ball, target, velocity):
    """Pause only new integral effort near rest, without changing P, D or the tilt."""
    if not RETURN_REST:
        return 1.
    offset = target - CENTER
    region = max(np.clip((50 - np.linalg.norm(offset)) / 15, 0, 1),
                 np.clip((min(offset) - 30) / 20, 0, 1))
    pause_extension = .75 * corner_weight(target) if CORNER_HOLD else 0.
    near = np.clip((6.0 + pause_extension - np.linalg.norm(ball - target)) / 2, 0, 1)
    slow = np.clip((6.0 - np.linalg.norm(velocity)) / 3, 0, 1)
    return 1. - (1. if RIM_GUARD else region) * near * slow


def home_weight(target):
    return float(np.clip((30. - np.linalg.norm(target-CENTER))/20., 0, 1)) if HOME_RETURN else 0.


def update_point_trim(trim, ball, target, velocity, frame_dt):
    """Add trim on stalled axes and unload trim that drives a rolling axis."""
    if PRECISE_POINT:
        return np.zeros(2)  # A single integrator handles load and static friction.
    error = POINT_AXES @ (target - ball)
    direction = np.sign(error)
    axis_velocity = POINT_AXES @ velocity
    off_target = np.clip((np.abs(error) - POINT_TRIM_DEADBAND) / 12, 0, 1)
    # Fade out accumulation between 1 and 4 mm/s, independently on each axis.
    motion = np.clip((np.abs(axis_velocity) - 1.0) / 3.0, 0, 1)
    step = direction * 2.2 * off_target * (1 - motion) * frame_dt
    if RETURN_REST:
        step *= rest_gain(ball, target, velocity)
    if HOME_RETURN:
        # At the center a stalled 6 mm error was charging both integrators.
        step *= 1 - .55 * home_weight(target) * np.clip((15.-np.linalg.norm(target-ball))/9., 0, 1)
    if SOFT_TRIM:
        # Retain a weak correction near rest so small offsets can still close.
        near = np.clip((5.0 - np.linalg.norm(target - ball)) / 1.5, 0, 1)
        slow = np.clip((5.0 - np.linalg.norm(velocity)) / 3.0, 0, 1)
        step *= 1 - 0.8 * near * slow
    if QUIET_TRIM:
        # Suppress only new stall trim. Keep the existing release and braking.
        near = np.clip((4.0 - np.linalg.norm(target - ball)) / 1.5, 0, 1)
        slow = np.clip((8.0 - np.linalg.norm(velocity)) / 3.0, 0, 1)
        step *= 1 - local_weight(target) * near * slow
    correcting = (trim * error >= 0) & (off_target > 0)
    drives_motion = trim * axis_velocity > 0
    decay = np.maximum(np.where(correcting, 0.0, 5.0), 6.0 * motion * drives_motion)
    # Limit the rate of unloading so the servo does not snap back to level.
    release = np.minimum(np.abs(trim) * -np.expm1(-decay * frame_dt), 7.0 * frame_dt)
    fraction = point_approach_fraction(ball, target)
    limit = POINT_NEAR_TRIM_LIMIT + fraction * (POINT_FAR_TRIM_LIMIT - POINT_NEAR_TRIM_LIMIT)
    return np.clip(trim - np.sign(trim) * release + step, -limit, limit)


def corner_weight(target):
    offset = target - CENTER
    if tuple(np.sign(offset)) not in CORNER_TILTS:
        return 0.
    return float(np.clip((25. - np.linalg.norm(np.abs(offset) - 68.)) / 15., 0., 1.))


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

def draw_home(elapsed):
    """Blend to the tested stationary gains over the last second of the return."""
    global POINT_P_SCALE, POINT_D_SCALE, POINT_I_RATE, NEAR_D, FINE_GAIN, ADAPT, QUIET
    w = min(1., max(0., elapsed-1-DRAW_PERIOD))
    if DRAW_CFG.get('stage') in ('hold','click'):
        w = 1.
    POINT_P_SCALE,POINT_D_SCALE,POINT_I_RATE = (
        (1-w)*DRAW_CFG[k]+w*v for k,v in zip(("p","d","i"),(3.35,1.36,.035)))
    NEAR_D,FINE_GAIN,ADAPT,QUIET = 1-.13*w,.22*w,.32*w,.28*w


def settling_trim(history, stamp, pose, distance, speed, reference):
    """Discount recently commanded changes before they appear in measured motion.

    Subtract the local running mean so a static leveling bias is unaffected.
    Bypass during travel and large disturbances. Never change edge braking.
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


def point_load_compensation(bias, ball, target, velocity, frame_dt):
    """Learn a bounded tilt near the selected target from signed position error."""
    if PRECISE_POINT:
        error = target - ball
        distance = np.linalg.norm(error)
        speed = np.linalg.norm(velocity)
        proximity = np.clip((75.-distance)/40., 0., 1.)
        learn = np.clip((40.-speed)/24., 0., 1.) * np.clip((45.-distance)/15., 0., 1.)
        # Avoid charging two separate corrections while the ball rests in tolerance.
        pause = np.clip((5.-distance)/.8, 0., 1.) * np.clip((6.-speed)/3., 0., 1.)
        rate = np.clip(POINT_I_RATE * (POINT_AXES @ error), -.65, .65)
        if ADAPT:
            # Unload faster on approach and learn a sustained offset near rest.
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
    # Apply the local correction only near this target, including as the ball slows.
    reach = max(radius, CENTER_BIAS_RANGE_MM) if CENTER_BIAS else radius
    proximity = np.clip(2 - np.linalg.norm(offset) / min(35.0, reach / 2), 0, 1)
    axis_error = POINT_AXES @ -offset
    signed_error = np.sign(axis_error) * np.maximum(0.0, np.abs(axis_error) - 1.0)
    slow = np.clip((65 - np.linalg.norm(velocity)) / 40, 0, 1)
    rate = np.clip(.025 * signed_error, -.5, .5) * (1 - .75 * local_weight(target))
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
        # Near lower-right targets, unload stored vertical tilt as the ball
        # rolls back. Integrate a bounded rate, never jump the output to level.
        extent = np.abs(target - CENTER) if RIM_GUARD else target - CENTER
        zone = np.clip((min(extent) - 30.) / 20., 0., 1.)
        excess = bias
        if RIGHT_BALANCE:
            weight, equilibrium = right_equilibrium(target)
            # Unload relative to the estimated holding tilt at a bounded rate.
            excess = bias - weight * equilibrium
            delta *= 1 - .45 * weight
        home = home_weight(target)
        if home > 0:
            # Don't learn the large transient error as a permanent tilt.
            # Relax toward the measured hold estimate if the surplus drives motion.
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
    if APPROACH_BLEND:
        # Above the lower-left target, applying full local tilt too soon may
        # stop the descent and push the ball right. Keep learning unchanged.
        x = float(np.clip((-offset[1] - 8.0) / 27.0, 0.0, 1.0))
        applied *= 1.0 - .65 * local_weight(target) * x*x*(3.0 - 2.0*x)
    return bias, applied


def point_velocity_reference(offset, kp, kd):
    offset = np.asarray(offset)
    distance = np.linalg.norm(offset)
    # Leave room for travel during the response delay, then for braking.
    delay_speed = POINT_BRAKING_ACCEL * POINT_RESPONSE_TIME
    braking_speed = np.sqrt(delay_speed**2 + 2 * POINT_BRAKING_ACCEL * distance) - delay_speed
    maximum = min(POINT_MAX_ROLL_SPEED, braking_speed)
    return offset * min(kp / max(kd, .15), maximum / max(distance, 1e-6))


def lateral_correction(offset, target, velocity, kp):
    """Assist lateral return during approach, without opposing a fast return."""
    distance = np.linalg.norm(offset)
    weight = local_weight(target) * np.clip((distance - 6) / 10, 0, 1) * np.clip((70 - distance) / 25, 0, 1)
    direction = np.sign(offset[0])
    closing = max(0.0, direction * velocity[0])
    remaining = max(0.0, abs(offset[0]) - .45 * closing)
    return POINT_AXES[:, 0] * direction * weight * min(1.2, .20 * kp * remaining)


def vertical_brake(offset, target, velocity, kp):
    """Reduce push along board Y when closing; leave holding and retreat alone."""
    distance_y = abs(offset[1])
    approach = max(0., np.sign(offset[1]) * velocity[1])
    weight = local_weight(target) * np.clip((distance_y - 6.) / 8., 0, 1)
    weight *= np.clip((55. - np.linalg.norm(offset)) / 20., 0, 1)
    advance = min(distance_y, EARLY_Y_S * approach)
    return -VERTICAL_PAIR * np.sign(offset[1]) * weight * min(.75, kp * advance / 10.)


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
        # Start outside the application radius, so the initial tilt is zero.
        weight = np.clip((25 - np.linalg.norm(target - CENTER - [68., 68.])) / 15, 0, 1)
        return weight * RETURN_START
    if RIGHT_BRAKE and not RIGHT_ONCE and np.linalg.norm(target - RIGHT_TARGET) <= 10:
        return RIGHT_SEED.copy()
    return local_weight(target) * LOCAL_SEED


class RightHandoff:
    """One approach per trial. Never reset the integrator when fading out."""
    def __init__(self, target):
        self.enabled = RIGHT_ONCE and np.linalg.norm(target - RIGHT_TARGET) <= 10.
        self.entry = None
        self.slow_time = 0.
        self.prev_slow = None
        self.last_trend = -float("inf")

    def update(self, stamp, distance, bias, speed=float("inf"), fresh=False):
        if not self.enabled:
            return 0., np.zeros(2)
        if self.entry is None and distance <= 5.:
            self.entry = stamp
        u = 0. if self.entry is None else min(1., max(0., (stamp - self.entry) / RIGHT_FADE_S))
        if RIGHT_GATED:
            if fresh:
                self.last_trend = stamp
            slow = distance <= 5. and speed <= 5. and stamp - self.last_trend <= .1
            if slow and self.prev_slow is not None and 0 < stamp - self.prev_slow <= .1:
                self.slow_time += stamp - self.prev_slow
            self.prev_slow = stamp if slow else None
            u = min(1., self.slow_time / RIGHT_FADE_S)
        weight = 1. - u*u*(3. - 2.*u)
        if u >= 1.:
            self.enabled = False
        proximity = np.clip(2. - distance / 35., 0., 1.)
        total = np.clip(bias + weight * RIGHT_SEED, -POINT_LOAD_LIMIT, POINT_LOAD_LIMIT)
        return weight, proximity * (total - bias)


def right_approach_brake(offset, target, velocity):
    """Extra downward-velocity damping near the right target. Nominal mm."""
    gap = offset[1]
    toward = velocity[1]
    if gap <= (-45 if BRAKE_THROUGH else 0) or gap >= 55 or toward <= 15 or np.linalg.norm(target - RIGHT_TARGET) > 10:
        return np.zeros(2)
    # Fade across the boundaries, including off-axis approaches.
    exit_weight = (gap + 45.) / 15. if BRAKE_THROUGH else gap / 9.
    w = min(1., (55. - gap) / 20., exit_weight)
    w *= np.clip((60. - abs(offset[0])) / 25., 0., 1.)
    return -VERTICAL_PAIR * w * min(1.6, .045 * (toward - 15.))


def lower_guard_pull(ball, target, velocity, drive, braking):
    """Extra inward tilt past the aim point, before or during lower-edge braking."""
    x, y = ball - CENTER
    vy = velocity[1]
    ahead = y + min(20., .25 * max(vy, 0.))
    if x <= 10 or ahead <= 90 or ball[1] <= target[1] or vy <= -25:
        return 0.
    weight = (min(1., (x - 10) / 25) * min(1., (ahead - 90) / 25)
              * min(1., (ball[1] - target[1]) / 12) * min(1., 1 + vy / 25))
    # Count existing inward position effort toward the floor. Leave D unchanged.
    inward = -(point_response[1] @ drive) / (point_response[1] @ VERTICAL_PAIR)
    need = max(0., LOWER_GUARD_MAX * weight - max(0., inward))
    # Scale the pair together to preserve its fitted direction at either D extreme.
    room = POINT_ANGLE_LIMIT + np.minimum(np.sign(VERTICAL_PAIR) * drive,
                                         np.sign(VERTICAL_PAIR) * (drive + braking))
    return max(0., min(need, np.min(room / np.abs(VERTICAL_PAIR))))


def rim_adjustment(ball, velocity, drive, braking):
    """Estimate clearance after braking. Add only missing inward drive."""
    direction = np.sign(ball - (BOARD - 1) / 2)
    clearance = np.minimum(ball, BOARD - 1 - ball)
    outward = direction * velocity
    speed = np.maximum(outward, 0.)
    travel = np.minimum(60., POINT_RESPONSE_TIME * speed + speed**2 / (2 * POINT_BRAKING_ACCEL))
    margin = 45.
    if EARLY_BOTTOM and direction[1] > 0:
        # Fade the advance at low speed outside the immediate danger zone.
        weight = np.clip(max(speed[1] / 20., (45. - clearance[1]) / 5.), 0., 1.)
        margin = np.array([45., 45. + weight * (BOTTOM_RIM_START - 45.)])
    risk = np.clip((margin - clearance + travel) / 25., 0., 1.)
    risk *= np.clip(1. + outward / 25., 0., 1.)
    if not risk.any():
        return np.zeros(2)
    pairs = np.column_stack((HORIZONTAL_PAIR, VERTICAL_PAIR))
    current = -direction * (point_response @ drive) / np.diag(point_response @ pairs)
    # Blend rather than jump when the actuator is still pushing outward.
    minimum = 3.5 * risk
    if BOTTOM_RECOVERY and direction[1] > 0:
        close = np.clip((45. - clearance[1]) / 15., 0., 1.)
        minimum[1] += (BOTTOM_PULL_MAX - 3.5) * close * risk[1]
    need = np.maximum(0., minimum - np.maximum(current, 0.) - risk * np.minimum(current, 0.))
    extra = pairs @ (-direction * need)
    # Scale both axes together, respecting travel with either the old or new D.
    sign = np.sign(extra)
    room = POINT_ANGLE_LIMIT - np.maximum(sign * drive, sign * (drive + braking))
    scale = min(1., float(np.min(np.maximum(room, 0.) / np.maximum(abs(extra), 1e-12))))
    return scale * extra


def target_packet(ball, target, velocity, frame_dt, level, kp, kd, *, entering=False, point_trim=None,
                  right_weight=1., guard_log=None, last_pose=None, rest_pose=None):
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
        # Start reducing the approach command 160 ms earlier near the chosen point.
        # Preserve normal feedback for stationary balls, retreating axes and edge braking.
        near = np.clip((35.0 - np.linalg.norm(offset)) / 20.0, 0.0, 1.0)
        axis_error = axes @ offset
        lookahead = .035 if PRECISE_POINT else .16
        advance = np.minimum(np.abs(axis_error), lookahead * np.maximum(0.0, np.sign(axis_error) * (10 * speed)))
        reference_speed -= near * np.sign(axis_error) * np.minimum(
            np.abs(reference_speed), kp / max(kd, .15) * advance / 10)
        # Beyond 15 mm, help slow axes reach their planned speed (speeds here are cm/s).
        # Fade the extra drive with distance and remove it as each axis catches up.
        far_weight = np.clip((np.linalg.norm(offset) - 15.0) / 35.0, 0, 1)
        toward = np.maximum(0, np.sign(reference_speed) * speed)
        shortfall = np.maximum(0, np.abs(reference_speed) - toward)
        extra_drive = EXTRA_SCALE * far_weight * np.sign(reference_speed) * np.minimum(.70 * shortfall, 2.8)
        if PRECISE_POINT and kp > 0 and FINE_GAIN:
            # Bounded correction for static friction. Taper when rolling, far
            # from the target or near zero; never alter the edge-brake mode.
            lead_error = axes @ (offset - .085 * velocity)
            factor = close * slow * min(1.,np.linalg.norm(offset)/3.)
            extra_drive += factor * FINE_GAIN * np.tanh(lead_error/5.)
        if LATERAL_DRIVE and kp > 0:
            extra_drive += lateral_correction(offset, target, velocity, kp)
        if EARLY_Y_S and kp > 0:
            extra_drive += vertical_brake(offset, target, velocity, kp)
        if RIGHT_BRAKE and kp > 0 and right_weight > 0:
            extra_drive += right_weight * right_approach_brake(offset, target, velocity)
        position_drive = np.clip(max(kd, .15) * reference_speed + point_trim + extra_drive,
                                 -POINT_ANGLE_LIMIT, POINT_ANGLE_LIMIT)
        # Reserve enough travel for braking at any setting of the D slider.
        # The STM32 can use the preceding frame's gain for one update.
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
            # Keep a quiet servo close to its prior output only while the
            # predicted ball remains near target. Full braking on exit.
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
    # Upstream PWM is centered at a fixed factory offset. Encode our mechanical
    # level as a reference bias. The STM32 still evaluates P and D and drives PWM.
    reference = measured + (position_drive + np.asarray(level)) / FIRMWARE_KP
    payload = bytearray(97)
    struct.pack_into('<5f', payload, 0, .04, *reference, *speed)
    payload[36] = 3  # Automatic; control and trajectory fields remain PID / point.
    struct.pack_into('<2f', payload, 48, *measured)
    # In upstream PID mode Y uses the parameters stored in the PV slots.
    struct.pack_into('<6f', payload, 56, FIRMWARE_KP[0], 0.0, kd, FIRMWARE_KP[1], kd,
                     0.0 if entering else smoothing)
    struct.pack_into('<f', payload, 92, frame_dt)
    payload[96] = 1
    return b'\xaa\x55' + payload + bytes((reduce(xor, payload, 0),))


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
            # A logo can notch the white mask without changing the ball's outline.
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

def track(warped, previous=None, find_laser=False, *, recover_white=False):
    global RECOVERED
    hsv = cv2.cvtColor(warped, cv2.COLOR_BGR2HSV)
    white = cv2.inRange(hsv, (0, 0, 157), (179, 105, 255))
    white[:12] = white[-12:] = white[:, :12] = white[:, -12:] = 0
    kernel = np.ones((3, 3), dtype=np.uint8)
    white = cv2.morphologyEx(white, cv2.MORPH_OPEN, kernel)
    white = cv2.morphologyEx(white, cv2.MORPH_CLOSE, kernel)
    # Reject distant candidates before ranking so they cannot hide the tracked ball.
    ball = contour_center(white, MIN_WHITE_BALL_AREA, 2550, .86 if recover_white else .69,
                          previous, 1250, max_distance=45, solid_outline=recover_white)
    if ball is None and recover_white and previous is not None:
        # Bright board reflections can merge with the white disk. Require
        # the same round object at two higher thresholds and a recent track.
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
        # A tracked ball can become dim on part of the board. Accept a round
        # candidate close to its last location, never a wider reacquisition.
        dim_white = cv2.inRange(hsv, (0, 0, 125), (179, 105, 255))
        dim_white[:12] = dim_white[-12:] = dim_white[:, :12] = dim_white[:, -12:] = 0
        dim_white = cv2.morphologyEx(dim_white, cv2.MORPH_OPEN, kernel)
        ball = contour_center(dim_white, MIN_WHITE_BALL_AREA, 2000, .88, previous, 1250,
                              max_distance=16, solid_outline=True)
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
    stroke_mode = False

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
        self.ball = self.laser = self.setpoint = None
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
        if self.mode.get() == LASER and self.laser is None:
            self.status.set('激光点还未识别。把光点移到板中央附近。')
            return
        if not self.send():
            return
        self.begin_control(now)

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
        self.handoff = RightHandoff(self.setpoint)
        self.start_button.state(['disabled'])
        self.status.set('自动运行中 · STM32 计算舵角')

    def pick_corners(self):
        if self.active or self.point_armed:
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
            self.last_tracked_ball = None
            self.status.set('四角已更新 · 请看预览是否圈住白球')
            return
        if self.mode.get() == PATH:
            if self.point_armed or (self.active and self.filming):
                return
            self.path.clear()
            self.redrawn = True
        self.set_clicked_target(fraction)

    def drag(self, event):
        if self.mode.get() == PATH and not self.point_armed and not (self.active and self.filming) and self.picking is None and self.display_rect is not None:
            l, t, w, h = self.display_rect
            self.set_clicked_target(((event.x - l) / w, (event.y - t) / h))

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
                self.handoff.enabled = False
                self.setpoint = point.copy()
            self.point_holding = False
            self.point_trim.fill(0)
            self.point_load_bias[:] = point_seed(point, self.ball)
        elif self.mode.get() == PATH:
            offset = point - CENTER
            point = CENTER + offset * min(1, 88 / max(np.linalg.norm(offset), 1))
            if not self.path or np.linalg.norm(self.path[-1] - point) > 3:
                self.path.append(point)

    def change_mode(self, _event):
        if self.active or self.point_armed:
            self.park('已回平 · 选好新目标后再启动')
        else:
            instructions = {POINT: '点板面选目标，或使用默认中心', CIRCLE: '准备绕圆 · 半径 30 mm，周期 12 秒',
                            EIGHT: '准备绕八字 · 周期 16 秒', PATH: '在板面上按住鼠标拖出路线',
                            LASER: '把红色激光点放到板中央附近'}
            self.status.set(instructions[self.mode.get()])

    def trajectory(self, elapsed):
        if DRAW_CFG.get('stage')=='click' and (self.session or {}).get('abort'):
            return CENTER.copy()
        mode = self.mode.get()
        if mode == PATH and self.stroke_mode:
            return CENTER + self.plan.at(elapsed)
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
        drawing = self.stroke_mode and self.mode.get() == PATH
        point_mode = self.mode.get() == POINT or drawing
        prior = self.last_tracked_ball if stamp - self.last_seen < .20 else None
        self.ball, self.laser = track(warped, prior, self.mode.get() == LASER, recover_white=point_mode)
        if self.active and self.ball is None and prior is not None and not getattr(self,'loss_saved',False):
            self.loss_saved=True
            import threading
            def keep(board, key):
                cv2.imencode('.png',board)[1].tofile('results/lost-'+str(key)+'.png')
            threading.Thread(target=keep,args=(warped.copy(),int(stamp*1000)),daemon=True).start()
        if self.ball is not None:self.loss_saved=False
        if not self.active and not self.point_armed:
            # Check the old loss region without issuing control commands.
            here=self.ball is not None and np.linalg.norm(self.ball-CENTER-[73,-20])<20
            self.right_frames=getattr(self,'right_frames',0)+int(here)
            self.right_run=getattr(self,'right_run',0)+1 if here else 0
            self.right_best=max(getattr(self,'right_best',0),self.right_run)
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

        if (self.active and point_mode and (BOTTOM_RECOVERY or RIGHT_BALANCE)
                and stamp - self.last_velocity_at > .30):
            self.park('测速超过 0.30 秒未更新，已回平')
        if self.active:
            if drawing:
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
            right_weight = 0. if RIGHT_ONCE else 1.
            guard_log = ([0.] * (3 if RIM_GUARD else 1)) if LOWER_GUARD else None
            transient = (0., 0.)
            if self.point_reacquiring and inside and trend is not None:
                self.point_reacquiring = False
                self.point_load_bias[:] = point_seed(self.goal)
                self.status.set('已重新识别 · 继续追踪目标')
            if point_mode and (self.ball is None or self.point_reacquiring):
                if not self.point_reacquiring:
                    self.status.set('暂未识别到球 · 保持水平并重新识别')
                self.point_reacquiring = True
                self.handoff.enabled = False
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
                if not self.edge_braking:
                    self.status.set('球正冲向边缘 · 制动中')
                self.point_holding = False
                self.point_trim.fill(0)
                self.send(packet=target_packet(self.ball, self.goal, self.velocity, frame_dt,
                                               self.level, 0, POINT_MAX_KD,
                                               entering=self.entering or not self.edge_braking,
                                               point_trim=self.point_trim, guard_log=guard_log))
                self.edge_braking = True
                self.handoff.enabled = False
                self.point_load_bias.fill(0)
                self.entering = False
            else:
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
                        # Offset derivative drag at the planned speed. Keep measured
                        # velocity and the true moving target in the feedback loop.
                        # Retain part of the rolling push when slowing to avoid sticking.
                        rolling=rate if DRAW_CFG.get("signed") else 1.-DRAW_CFG.get("couple",.55)*(1.-rate)
                        if DRAW_CFG.get("signed"):
                            axis=tangent/max(6.,np.linalg.norm(tangent))
                            # Trim rolling push only when ahead and moving faster
                            # than the reference. Avoid another braking pulse when
                            # a slow ball is already waiting for the crosshair.
                            ahead_mm=axis@(self.ball-self.goal)
                            excess=axis@(self.velocity-rate*tangent)
                            rolling*=1.-DRAW_CFG.get("coast",.12)*np.clip(ahead_mm/7.,0,1)*np.clip(excess/15.,0,1)
                        feed = FEED * rolling * kd * POINT_D_SCALE * (POINT_AXES @ tangent) / 10.
                        # Along-track lag matters less than shape in a demo.
                        # Reduce only tangential position gain near the drawing;
                        # keep the real time target in the log and full braking.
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
                            # Dampen recent departures from the rolling tilt,
                            # preserving steady slope and centripetal drive.
                            pose=np.asarray(self.angles)-self.level-local-self.point_load_bias
                            pose-=ACCEL*np.clip(POINT_AXES@accel*rate**2,-40.,40.)/40.
                            self.pending_tilts.append((stamp, pose))
                            self.pending_tilts=[z for z in self.pending_tilts if stamp-z[0]<.48]
                            recent=np.mean([z[1] for z in self.pending_tilts if stamp-z[0]<.095],axis=0)
                            slow=np.mean([z[1] for z in self.pending_tilts],axis=0)
                            gain=min(.48,DRAW_CFG['predict']*4.)
                            feed-=fade*np.clip(gain*(recent-slow),-.72,.72)
                        if DRAW_CFG['stage']=='eight' and fade:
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
                    if RIGHT_ONCE:
                        right_weight, transient = self.handoff.update(
                            stamp, np.linalg.norm(self.ball - self.setpoint), self.point_load_bias,
                            np.linalg.norm(self.velocity), trend is not None)
                        holding_tilt += transient
                else:
                    desired = self.trajectory(stamp - self.phase_start)
                    offset = desired - self.setpoint
                    self.setpoint += offset * min(1, 25 * frame_dt / max(1.e-6, np.linalg.norm(offset)))
                self.send(packet=target_packet(self.ball, self.setpoint, self.velocity, frame_dt, self.level,
                                               kp, kd, entering=self.entering, right_weight=right_weight, guard_log=guard_log,
                                               point_trim=self.point_trim + holding_tilt if point_mode else None,
                                               last_pose=self.angles,rest_pose=lock[1] if lock else None))
                self.entering = False
            logged_ball = self.ball - CENTER if self.ball is not None else ('', '')
            logged_target = self.setpoint - CENTER
            self.rows.append((round(stamp - self.started, 4), self.mode.get(), *logged_ball,
                              *logged_target, *(self.angles or ('', '')), self.ball is not None,
                              kp, kd, *self.point_trim, self.point_holding, self.edge_braking,
                              self.point_reacquiring, *self.point_load_bias)
                             + ((right_weight, *transient) if RIGHT_ONCE else ())
                             + (tuple(guard_log) if LOWER_GUARD else ())
                             + ((*self.velocity, stamp-self.last_velocity_at if point_mode else '')
                                if RIGHT_BALANCE else ())
                             + ((sparse_fit,) if RIGHT_BALANCE and not BOTTOM_RECOVERY else ())
                             + ((self.path_clock.u,self.path_clock.rate) if self.stroke_mode else ()))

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
        if RIGHT_BRAKE and point_mode and not self.active and np.linalg.norm(planned - RIGHT_TARGET) <= 10:
            x, y = map(int, camera_to_board([planned - [0., 130.]], inverse)[0])
            cv2.circle(annotated, (x, y), 34, (220, 95, 255), 3, cv2.LINE_AA)
            cv2.putText(annotated, 'START', (x+41, y+7), cv2.FONT_HERSHEY_SIMPLEX,
                        .8, (220, 95, 255), 2, cv2.LINE_AA)
        if LOCAL_LOAD and point_mode and not self.active and local_weight(planned) == 1:
            # Visual only. Match the measured starting position in approach run 2.
            x, y = map(int, camera_to_board([planned + [5.75, -138.12]], inverse)[0])
            cv2.circle(annotated, (x, y), 34, (220, 95, 255), 3, cv2.LINE_AA)
            cv2.putText(annotated, 'START', (x+41, y+7), cv2.FONT_HERSHEY_SIMPLEX,
                        .8, (220, 95, 255), 2, cv2.LINE_AA)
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
