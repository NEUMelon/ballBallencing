"""正式固件的手动舵角报文、回读解析及两轴响应标定。"""

from functools import reduce
from operator import xor
import re
import struct

import numpy as np


RESPONSE = np.array([[-2.0, -59.0], [54.0, -22.0]])
STATE = re.compile(rb'"Servo_X":(-?\d+\.\d{2}),"Servo_Y":(-?\d+\.\d{2}),')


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
