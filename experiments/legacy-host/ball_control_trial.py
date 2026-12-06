"""Camera feedback for centering a white ball on the current bench setup."""

import argparse
from collections import deque
import csv
from datetime import datetime
from functools import reduce
from operator import xor
from pathlib import Path
import re
import struct
from time import perf_counter as monotonic, sleep

import cv2
from cv2_enumerate_cameras import enumerate_cameras
import numpy as np
import serial
from serial.tools.list_ports import comports


LEVEL = np.array([-14.5, -7.5])
BOARD_CORNERS = np.float32([(242, 35), (670, 44), (672, 497), (217, 474)])
BOARD_SIZE = 300
ROI_MARGIN = 22
CONTROL_LIMIT = 8
BRAKING_LIMIT = 20
RESPONSE = np.array([[-2.0, -59.0], [54.0, -22.0]])
SPEED_LIMIT = 25  # Approximate mm/s in the central area of the calibrated view.
START_RADIUS = 52
SETTLED_RADIUS = 18
WINDOW = "White ball - centering trial (Esc to stop)"
STATE = re.compile(rb'"Servo_X":(-?\d+\.\d{2}),"Servo_Y":(-?\d+\.\d{2}),')


class StopTrial(RuntimeError):
    pass


def send_pose(link, pose):
    payload = bytearray(97)
    payload[36] = 1  # Existing firmware manual mode.
    struct.pack_into("<ff", payload, 40, *pose)
    struct.pack_into("<6f", payload, 56, -1, -1, -1, -1, -1, 0)
    struct.pack_into("<4f", payload, 80, 1, 0.5, 1, 0.02)
    packet = b"\xAA\x55" + payload + bytes([reduce(xor, payload, 0)])
    link.write(packet)
    link.flush()


def read_pose(data):
    replies = STATE.findall(data)
    return tuple(map(float, replies[-1])) if replies else None


def return_to_level(link):
    actual = None
    for _ in range(4):
        link.reset_input_buffer()
        send_pose(link, LEVEL)
        sleep(0.24)
        actual = read_pose(link.read_all())
        if actual == tuple(LEVEL):
            print(f'STM32 confirmed return to level: {actual}', flush=True)
            return
    raise StopTrial(f'Level command sent but no matching reply: {actual}')


def white_ball(view, previous, max_jump=55):
    hsv = cv2.cvtColor(view, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 0, 135), (179, 100, 255))
    mask[:ROI_MARGIN] = mask[-ROI_MARGIN:] = 0
    mask[:, :ROI_MARGIN] = mask[:, -ROI_MARGIN:] = 0
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    for contour in contours:
        area = cv2.contourArea(contour)
        if not 50 <= area <= 2100:
            continue
        perimeter = cv2.arcLength(contour, True)
        if 4 * np.pi * area / perimeter**2 < 0.59:
            continue
        _, _, width, height = cv2.boundingRect(contour)
        if not 0.60 <= width / height <= 1.67:
            continue
        moments = cv2.moments(contour)
        point = np.array([moments['m10'], moments['m01']]) / moments['m00']
        distance = np.linalg.norm(point - previous)
        if distance < max_jump:
            candidates.append((distance, point))
    return min(candidates, key=lambda candidate: candidate[0])[1] if candidates else None


def velocity(samples, count=5):
    recent = list(samples)[-count:]
    times = np.array([sample[0] for sample in recent])
    positions = np.array([sample[1] for sample in recent])
    if len(times) < count or times[-1] - times[0] < (count - 1) * 0.017:
        raise StopTrial('Too few valid camera observations to estimate velocity')
    return np.polyfit(times - times[-1], positions, 1)[0]


def trial(camera, link, csv_log, seconds, disturbance_test, circle_radius=0.0, circle_period=12.0):
    target = np.array([150.0, 150.0])
    square = np.float32([(0, 0), (299, 0), (299, 299), (0, 299)])
    transform = cv2.getPerspectiveTransform(BOARD_CORNERS, square)
    history = deque(maxlen=12)
    ball = target.copy()
    pose = LEVEL.copy()
    state = None
    missed = 0
    missing_since = None
    started = monotonic()
    last_reply = started

    def observe(stage, waiting=False):
        nonlocal ball, missed, missing_since, state, last_reply
        ok, frame = camera.read()
        if not ok or frame.shape[:2] != (1080, 1920):
            raise StopTrial('Camera lost the expected 1080p frame')
        view = cv2.warpPerspective(cv2.resize(frame, (960, 540)), transform, (BOARD_SIZE, BOARD_SIZE))
        now = monotonic()
        max_jump = 95 if not waiting and not disturbance_test and missed >= 3 else 55
        detected = white_ball(view, ball, max_jump)
        if detected is None:
            missed += 1
            missing_since = missing_since or now
        else:
            missed = 0
            missing_since = None
            ball = detected
            history.append((now, ball.copy()))
        next_state = read_pose(link.read_all())
        if next_state is not None:
            state = next_state
            last_reply = now
        cv2.drawMarker(view, (150, 150), (15, 235, 15), cv2.MARKER_CROSS, 16, 1)
        if detected is not None:
            cv2.circle(view, tuple(np.rint(ball).astype(int)), 12, (0, 220, 255), 1)
        cv2.putText(view, stage, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (240, 240, 240), 1)
        if state is not None:
            cv2.putText(view, f'STM32  X {state[0]:+.1f}   Y {state[1]:+.1f}', (8, 285),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (240, 240, 240), 1)
        cv2.imshow(WINDOW, view)
        key = cv2.waitKey(1) & 0xff
        if key in (27, ord('q')) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
            raise StopTrial('Trial stopped at the preview window')
        # A hand or a fast ball can hide the white contour for several frames.
        # Keep the loop alive briefly so a transient occlusion does not end the demo.
        if not waiting and missing_since is not None and now - missing_since > (0.16 if disturbance_test else 3.0):
            raise StopTrial('White ball lost')
        if np.max(np.abs(ball - target)) > 120 and not waiting:
            raise StopTrial('White ball approached the board edge')
        if waiting and missed >= 3:
            ball = target.copy()
            history.clear()
        csv_log.writerow((f'{now - started:.3f}', stage, *np.round(ball, 2), detected is not None, *pose,
                          *(state if state is not None else ('', ''))))
        if now - last_reply > 0.45:
            raise StopTrial('STM32 replies stopped')

    def hold(stage, seconds):
        deadline = monotonic() + seconds
        while monotonic() < deadline:
            observe(stage)
        if state is None or not np.allclose(state, pose, atol=0.006, rtol=0):
            raise StopTrial(f'STM32 reply did not confirm {stage}: {state}')

    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
    cv2.resizeWindow(WINDOW, 570, 570)
    ready_by = monotonic() + 35.0 if disturbance_test or seconds is not None else float('inf')
    steady_since = None
    print('Waiting for a stationary white ball near the center', flush=True)
    while monotonic() < ready_by:
        observe('Place ball near the cross', waiting=True)
        stable = (missed == 0 and len(history) >= 8 and np.linalg.norm(ball - target) < START_RADIUS
                  and np.linalg.norm(velocity(history)) < 12)
        if stable:
            steady_since = steady_since or monotonic()
            if monotonic() - steady_since >= 0.55:
                break
        else:
            steady_since = None
    else:
        raise StopTrial(f'No stationary white ball within {START_RADIUS} mm of the center')
    if state != tuple(LEVEL):
        raise StopTrial(f'STM32 did not confirm level: {state}')
    print(f'Ball detected at {np.round(ball, 1)} mm on the board', flush=True)

    # The delayed model was fitted to both output and rolling data in the M06 test.
    acceleration_to_servo = np.linalg.inv(RESPONSE)
    duration = f'for {seconds:g} seconds' if seconds is not None else 'until Esc'
    print(f'Centering feedback active {duration}.', flush=True)
    velocity_filtered = velocity(history)
    entered = monotonic()
    previous_time = entered
    integral_acceleration = np.zeros(2)
    previous_error = ball - target
    settled_since = None
    # Start by holding the calibrated level. Enter active correction after a
    # deliberate disturbance moves the ball away from the centre.
    holding_position = True
    waiting_for_ball = False
    next_axis = 0
    disturbance = None
    recovered_axes = []
    closest = np.linalg.norm(ball - target)
    deadline = entered + seconds if seconds is not None else float('inf')
    while monotonic() < deadline:
        if circle_radius > 0:
            phase = 2 * np.pi * (monotonic() - entered) / circle_period
            target[:] = np.array([150.0, 150.0]) + circle_radius * np.array([np.cos(phase), np.sin(phase)])
        stage = 'Waiting for ball to reappear' if waiting_for_ball else 'Centering'
        observe(stage if disturbance is None else f'Recovering {"XY"[next_axis - 1]}')
        if missed:
            if not disturbance_test and missed >= 3:
                history.clear()
                if not waiting_for_ball:
                    pose[:] = LEVEL
                    send_pose(link, pose)
                    waiting_for_ball = True
                    holding_position = False
                    settled_since = None
                    integral_acceleration.fill(0)
            continue
        velocity_count = min(len(history), 3 if waiting_for_ball else 5)
        if velocity_count < 3 or history[-1][0] - history[-velocity_count][0] < (velocity_count - 1) * 0.017:
            continue
        measured_velocity = velocity(history, velocity_count)
        if waiting_for_ball:
            velocity_filtered = measured_velocity
            waiting_for_ball = False
        else:
            velocity_filtered = 0.23 * velocity_filtered + 0.77 * measured_velocity
        error = ball - target
        distance = float(np.linalg.norm(error))
        speed = float(np.linalg.norm(velocity_filtered))
        closest = min(closest, distance)
        now = monotonic()
        if distance <= SETTLED_RADIUS and speed <= 18:
            settled_since = settled_since or now
        else:
            settled_since = None
        if disturbance is not None:
            origin, peak, injected_at = disturbance
            peak = max(peak, float(np.linalg.norm(ball - origin)))
            disturbance = (origin, peak, injected_at)
            if settled_since is not None and now - settled_since >= 1.0 and now - injected_at >= 1.4:
                axis = 'XY'[next_axis - 1]
                print(f'{axis} disturbance: moved {peak:.1f} mm, settled at {distance:.1f} mm', flush=True)
                if peak >= 6:
                    recovered_axes.append(axis)
                disturbance = None
                settled_since = now
        elif disturbance_test and next_axis < 2 and settled_since is not None and now - settled_since >= 2:
            origin = ball.copy()
            pose[next_axis] = min(pose[next_axis] + 3.5, LEVEL[next_axis] + CONTROL_LIMIT)
            send_pose(link, pose)
            hold(f'Disturbance {"XY"[next_axis]}', 0.18)
            disturbance = (origin, 0.0, monotonic())
            next_axis += 1
            settled_since = None
            holding_position = False
            continue

        dt = min(now - previous_time, 0.1)
        previous_time = now
        if holding_position and (distance > 22 or speed > 22):
            holding_position = False
        if circle_radius <= 0 and settled_since is not None and now - settled_since >= 0.55:
            holding_position = True
        if holding_position:
            continue
        centering_weight = max(0.0, 1 - 7 / max(distance, 1))
        desired_velocity = np.clip(-0.9 * centering_weight * error, -SPEED_LIMIT, SPEED_LIMIT)
        integral_acceleration[error * previous_error < 0] = 0
        previous_error = error
        if speed < 30 and distance > 8:
            integral_acceleration = np.clip(integral_acceleration - 0.4 * error * dt, -75, 75)
        outward = (np.abs(velocity_filtered) > 32) & ((error * velocity_filtered > 0) | (np.abs(error) < 18))
        stopping_position = error + velocity_filtered * (0.10 + np.abs(velocity_filtered) / 850)
        urgent = outward & ((np.abs(stopping_position) > 65) | (np.abs(velocity_filtered) > 105))
        velocity_gain = np.where(urgent, 5.2, np.where(outward, 3.7, 1.85))
        desired_acceleration = velocity_gain * (desired_velocity - velocity_filtered) + integral_acceleration
        increment = acceleration_to_servo @ desired_acceleration
        # Tiny servo increments can get absorbed by linkage play when reversing.
        if distance > 28 and speed < 24:
            compensation = 1.7 * min((distance - 28) / 20, 1) * (1 - speed / 24)
            increment += compensation * np.clip(increment / 0.8, -1, 1)
        limit, step = (BRAKING_LIMIT, 5.0) if urgent.any() else (CONTROL_LIMIT, 2.6)
        if not disturbance_test and circle_radius <= 0:
            limit, step = min(limit, 6.0), min(step, 0.8)
        increment = np.clip(increment, -limit, limit)
        pose += np.clip(LEVEL + increment - pose, -step, step)
        send_pose(link, pose)
    elapsed_settled = 0 if settled_since is None else monotonic() - settled_since
    print(f'Feedback completed: closest={closest:.1f} mm, end={distance:.1f} mm, '
          f'final settled interval={elapsed_settled:.1f} s, disturbance recoveries={recovered_axes}', flush=True)
    if disturbance_test and (len(recovered_axes) != 2 or elapsed_settled < 2):
        raise StopTrial('Did not verify settled recovery from both disturbances')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace', nargs='?', type=Path, help='CSV log path (defaults to a timestamped project log)')
    parser.add_argument('--seconds', type=float, help='Optional time limit after detecting the ball')
    parser.add_argument('--disturbance-test', action='store_true', help='Apply and check one short pulse on each axis')
    parser.add_argument('--circle', action='store_true', help='Move the ball target slowly around the board center')
    parser.add_argument('--circle-radius', type=float, default=20.0, help='Circle radius in calibrated mm')
    parser.add_argument('--circle-period', type=float, default=12.0, help='Circle period in seconds')
    args = parser.parse_args()
    if args.disturbance_test and args.seconds is None:
        args.seconds = 24
    if args.seconds is not None and not 1 <= args.seconds <= 120:
        parser.error('--seconds must be between 1 and 120')
    if args.circle_radius <= 0 or args.circle_radius > 45:
        parser.error('--circle-radius must be between 0 and 45 mm')
    if args.circle_period < 4:
        parser.error('--circle-period must be at least 4 seconds')
    if args.trace is None:
        now = datetime.now()
        folder = Path(__file__).resolve().parent / '调试证据' / now.strftime('%Y-%m-%d')
        folder.mkdir(parents=True, exist_ok=True)
        args.trace = folder / now.strftime('白球闭环-%H%M%S-%f.csv')
    cv2.setLogLevel(0)
    cameras = [entry for entry in enumerate_cameras(cv2.CAP_MSMF)
               if (entry.vid, entry.pid) == (0x0C45, 0x6368)]
    ports = [entry.device for entry in comports() if (entry.vid, entry.pid) == (0x1A86, 0x7523)]
    if len(cameras) != 1 or len(ports) != 1:
        raise SystemExit('Expected one Yahboom camera and one CH340')
    camera = cv2.VideoCapture(cameras[0].index, cv2.CAP_MSMF)
    try:
        camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        camera.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
        camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
        camera.set(cv2.CAP_PROP_FPS, 30)
        for _ in range(18):
            ok, _ = camera.read()
        if not ok:
            raise StopTrial('Yahboom camera returned no frames')
        with serial.Serial(ports[0], 921600, timeout=0.2, write_timeout=0.4) as link:
            link.reset_input_buffer()
            sleep(0.25)
            initial = read_pose(link.read_all())
            if initial != tuple(LEVEL):
                raise StopTrial(f'Expected initial level {tuple(LEVEL)}, received {initial}')
            with args.trace.open('x', buffering=1, newline='', encoding='utf-8') as trace_file:
                writer = csv.writer(trace_file)
                writer.writerow(('time_s', 'stage', 'ball_x_mm', 'ball_y_mm', 'observed',
                                 'servo_x_deg', 'servo_y_deg', 'reported_x_deg', 'reported_y_deg'))
                try:
                    trial(camera, link, writer, args.seconds, args.disturbance_test,
                          args.circle_radius if args.circle else 0.0, args.circle_period)
                finally:
                    return_to_level(link)
    finally:
        camera.release()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    try:
        main()
    except StopTrial as error:
        raise SystemExit(f'Trial stopped: {error}') from error
