"""고정 카메라의 자리와 좌표 변환. Isaac Sim과 ROS 없이 쓸 수 있는 계산만 둔다.

ROS의 카메라 좌표는 x가 영상의 오른쪽, y가 아래, z가 앞이다.
Isaac Sim(USD)의 카메라는 y가 위, z가 뒤라서 x축으로 180도 돌아가 있다. 이 차이를 여기서만 다룬다.
"""
import math

import numpy as np

# RealSense D435의 색 영상과 비슷한 값 [추측]. 가로 시야각은 약 55도다.
WIDTH, HEIGHT = 640, 480
FOCAL = 615.0  # [픽셀]

# 큐브가 놓이는 곳과 목표 상자를 함께 담는 중심 [m, 로봇 베이스 좌표]
TARGET = (0.45, -0.08, 0.03)
DISTANCE = 1.0  # [m]

ROS_FROM_USD = np.diag([1.0, -1.0, -1.0])


def eye_position(azimuth_deg, elevation_deg, distance=DISTANCE, target=TARGET):
    """카메라 자리. 방위각 0은 로봇의 맞은편, 90은 로봇의 왼쪽(+y), 높이각 90은 바로 위다."""
    a, e = math.radians(azimuth_deg), math.radians(elevation_deg)
    return np.array(target) + distance * np.array(
        [math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])


def look_at(eye, target=TARGET):
    """target을 보는 카메라의 자세. 카메라 좌표의 점에 곱하면 베이스 좌표가 되는 4x4 행렬."""
    eye, target = np.asarray(eye, float), np.asarray(target, float)
    forward = (target - eye) / np.linalg.norm(target - eye)
    right = np.cross(forward, [0.0, 0.0, 1.0])
    if np.linalg.norm(right) < 1e-6:  # 똑바로 내려다볼 때는 영상의 위쪽을 로봇 쪽(-x)으로 정한다.
        right = np.array([0.0, 1.0, 0.0])
    right /= np.linalg.norm(right)
    pose = np.eye(4)
    pose[:3, :3] = np.column_stack([right, np.cross(forward, right), forward])
    pose[:3, 3] = eye
    return pose


def to_usd(base_from_camera):
    """같은 카메라를 USD의 축으로 나타낸 4x4 행렬."""
    out = base_from_camera.copy()
    out[:3, :3] = base_from_camera[:3, :3] @ ROS_FROM_USD
    return out


def quaternion_xyzw(rotation):
    """회전 행렬을 쿼터니언으로. 가장 큰 성분부터 구해 0으로 나누는 것을 피한다."""
    r = np.asarray(rotation)
    squares = np.array([1 + r[0, 0] - r[1, 1] - r[2, 2], 1 - r[0, 0] + r[1, 1] - r[2, 2],
                        1 - r[0, 0] - r[1, 1] + r[2, 2], 1 + np.trace(r)])
    i = int(np.argmax(squares))
    rows = [
        [squares[0], r[0, 1] + r[1, 0], r[0, 2] + r[2, 0], r[2, 1] - r[1, 2]],
        [r[0, 1] + r[1, 0], squares[1], r[1, 2] + r[2, 1], r[0, 2] - r[2, 0]],
        [r[0, 2] + r[2, 0], r[1, 2] + r[2, 1], squares[2], r[1, 0] - r[0, 1]],
        [r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1], squares[3]],
    ]
    q = np.array(rows[i])
    return q / np.linalg.norm(q)


def rotation_from_xyzw(q):
    x, y, z, w = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def project(point, k, base_from_camera):
    """베이스 좌표의 점이 찍히는 픽셀 (u, v)와 거리 영상의 값. k는 CameraInfo의 K."""
    r, t = base_from_camera[:3, :3], base_from_camera[:3, 3]
    x, y, z = r.T @ (np.asarray(point, float) - t)
    return k[0] * x / z + k[2], k[4] * y / z + k[5], z


def unproject(u, v, depth, k, base_from_camera):
    """픽셀과 거리 영상의 값을 베이스 좌표의 점으로 되돌린다."""
    point = np.array([(u - k[2]) / k[0] * depth, (v - k[5]) / k[4] * depth, depth, 1.0])
    return (base_from_camera @ point)[:3]


# compare_views.py로 정한 자리. 로봇 맞은편 20~45도는 위치를 읽는 순간에 큐브가 전부 보였다.
# 높을수록 윗면이 크게 보이고, 낮을수록 쥐고 옮길 때 손에 덜 가려서 가운데 값을 골랐다.
AZIMUTH, ELEVATION = 0.0, 35.0
BASE_FROM_CAMERA = look_at(eye_position(AZIMUTH, ELEVATION))
