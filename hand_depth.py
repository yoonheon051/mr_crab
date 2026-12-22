"""깊이 영상에서 손까지의 거리를 잰다 (hand_teleop.py --depth). ROS·OpenCV 는 쓰지 않는다.

컬러에 맞춘(aligned) 깊이 영상을 받는다. 그러면 컬러 영상에서 찾은 손 좌표를 깊이 영상에 그대로 쓸 수 있다.
"""
from collections import deque

import numpy as np

NEAR, FAR = 0.15, 1.5             # 이 밖의 값은 손이 아니라고 본다 (m). 0 은 RealSense 가 거리를 못 잰 화소
KNUCKLES = (5, 9, 13, 17)         # 손가락 뿌리 (MediaPipe 랜드마크 번호). 손목은 0
ALONG = (0.4, 0.6, 0.8)           # 손목 → 손가락 뿌리 사이에서 재는 위치. 손 테두리는 배경과 섞여서 쓰지 않는다
MIN_VALID = 0.3                   # 손바닥에서 재려던 화소 중 이만큼은 유효해야 한다


def to_array(height, width, step, encoding, data, big_endian=False):
    """sensor_msgs/Image 의 깊이 → (2차원 배열, 값 1 이 몇 m 인지). 모르는 형식이면 ValueError."""
    if encoding in ("16UC1", "mono16"):
        dtype, unit = np.dtype(np.uint16), 0.001
    elif encoding == "32FC1":
        dtype, unit = np.dtype(np.float32), 1.0
    else:
        raise ValueError(f"깊이 영상이 아닙니다: {encoding}")
    dtype = dtype.newbyteorder(">" if big_endian else "<")
    rows = np.frombuffer(data, np.uint8).reshape(height, step)[:, : width * dtype.itemsize]
    return np.ascontiguousarray(rows).view(dtype).reshape(height, width), unit


def hand_distance(depth, unit, points):
    """손바닥까지의 거리 (m). points = 손 랜드마크 21개의 정규화 좌표 (x, y). 믿을 만한 값이 모자라면 None.

    손바닥 안쪽 12곳에서 작은 네모를 읽어 중앙값을 쓴다. 빈 화소나 배경이 조금 섞여도 값이 튀지 않는다."""
    h, w = depth.shape
    r = max(1, round(w / 320))    # 640x480 이면 5x5 화소
    total, found = 0, []
    wx, wy = points[0]
    for k in KNUCKLES:
        for s in ALONG:
            total += (2 * r + 1) ** 2
            u, v = int((wx + s * (points[k][0] - wx)) * w), int((wy + s * (points[k][1] - wy)) * h)
            if 0 <= u < w and 0 <= v < h:
                found.append(depth[max(0, v - r): v + r + 1, max(0, u - r): u + r + 1].ravel())
    if not found:
        return None
    d = np.concatenate(found).astype(float) * unit
    d = d[(d >= NEAR) & (d <= FAR)]    # NaN 도 여기서 빠진다
    return float(np.median(d)) if d.size >= MIN_VALID * total else None


class DepthBuffer:
    """최근 깊이 영상 몇 장. 손 인식이 끝났을 때, 그 컬러 영상과 찍힌 시각이 가장 가까운 것을 고른다."""

    def __init__(self, size=8, max_gap=0.1):
        self.frames, self.max_gap = deque(maxlen=size), max_gap

    def add(self, stamp, depth, unit):
        self.frames.append((stamp, depth, unit))

    def nearest(self, stamp):
        """(깊이 배열, 단위) 또는 None (시각이 max_gap 초보다 떨어진 것뿐일 때)."""
        best = min(list(self.frames), key=lambda f: abs(f[0] - stamp), default=None)
        return best[1:] if best and abs(best[0] - stamp) <= self.max_gap else None
