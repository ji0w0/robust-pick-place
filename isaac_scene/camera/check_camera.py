#!/usr/bin/env python3
"""카메라 토픽과 좌표 변환이 맞는지, 큐브를 여러 곳에 놓고 정답과 비교한다.

    isaac_scene/run_scene.sh --headless --camera
    python3 isaac_scene/camera/check_camera.py --out check.csv

빨간 픽셀을 거리 영상으로 베이스 좌표의 점으로 바꾸고, 그중 윗면의 점을 평균해 정답(/cube_pose)과 비교한다.
카메라 정보, /tf_static, 두 영상의 정렬 중 하나라도 틀리면 어긋난다. 팔이 가리지 않는 장면의 점검용이고,
실험에 쓸 큐브 위치 계산이 아니다.
"""
import argparse
import csv
import math
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import CameraInfo, Image
from tf2_msgs.msg import TFMessage

import camera_geometry as cg

CUBE = 0.05
LIMIT = 0.003  # [m] 이보다 어긋나면 실패. 카메라에서 픽셀 하나는 약 1.6 mm다.
# 실험에서 큐브를 놓는 범위의 네 귀퉁이와 가운데, 그리고 목표 상자 안
PLACES = [(0.45, 0.05, 0.0), (0.35, -0.10, 0.6), (0.35, 0.20, -0.6), (0.55, -0.10, -0.3), (0.55, 0.20, 0.3),
          (0.50, -0.35, 0.0)]


def seconds(stamp):
    """0.1 ms로 반올림한다. 같은 순간이라도 Isaac Sim의 영상과 우리 노드의 시각은 마지막 자리가 다를 수 있다."""
    return round(stamp.sec + stamp.nanosec * 1e-9, 4)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", required=True)
    args = p.parse_args()

    rclpy.init()
    node = rclpy.create_node("check_camera")
    got, frames, poses = {}, {}, {}

    def keep(kind):
        return lambda m: frames.setdefault(seconds(m.header.stamp), {}).update({kind: m})

    def on_tf(message):
        for t in message.transforms:
            if t.child_frame_id == "camera_optical_frame":
                got["tf"] = t

    node.create_subscription(Image, "camera/color/image_raw", keep("color"), 10)
    node.create_subscription(Image, "camera/depth/image_raw", keep("depth"), 10)
    node.create_subscription(CameraInfo, "camera/camera_info", keep("info"), 10)
    node.create_subscription(PoseStamped, "cube_pose", lambda m: poses.update({seconds(m.header.stamp): m.pose}), 10)
    node.create_subscription(TFMessage, "/tf_static", on_tf,
                             QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    place = node.create_publisher(PoseStamped, "set_cube_pose", 1)

    def spin(duration):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

    spin(3.0)
    if "tf" not in got:
        sys.exit("/tf_static에 카메라 좌표가 없음")
    t = got["tf"].transform
    if got["tf"].header.frame_id != "panda_link0":
        sys.exit(f"카메라의 기준 좌표가 {got['tf'].header.frame_id}")
    base = np.eye(4)
    base[:3, :3] = cg.rotation_from_xyzw([t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w])
    base[:3, 3] = [t.translation.x, t.translation.y, t.translation.z]

    rows = []
    for x, y, yaw in PLACES:
        message = PoseStamped()
        message.header.frame_id = "panda_link0"
        message.pose.position.x, message.pose.position.y, message.pose.position.z = x, y, CUBE / 2
        message.pose.orientation.w, message.pose.orientation.z = math.cos(yaw / 2), math.sin(yaw / 2)
        place.publish(message)
        spin(1.5)
        frames.clear()
        poses.clear()
        spin(1.0)
        # 세 토픽과 정답의 시각이 모두 같은 장면만 쓴다.
        stamps = [s for s, f in frames.items() if len(f) == 3 and s in poses]
        if not stamps:
            sys.exit(f"시각이 같은 영상이 없음: 영상 {sorted(frames)[:3]}, 정답 {sorted(poses)[:3]}")
        s = max(stamps)
        color, depth, info = (frames[s][k] for k in ("color", "depth", "info"))
        rgb = np.frombuffer(color.data, np.uint8).reshape(color.height, color.width, -1)[..., :3].astype(int)
        z = np.frombuffer(depth.data, np.float32).reshape(depth.height, depth.width)
        if color.encoding != "rgb8" or depth.encoding != "32FC1":
            sys.exit(f"모르는 영상 형식: {color.encoding}, {depth.encoding}")
        red = (rgb[..., 0] > 100) & (rgb[..., 0] > 1.5 * rgb[..., 1]) & (rgb[..., 0] > 1.5 * rgb[..., 2])
        v, u = np.nonzero(red)
        # 픽셀 번호는 왼쪽 위 모서리부터 세므로 가운데는 0.5를 더한 곳이다.
        points = np.array([cg.unproject(a + 0.5, b + 0.5, z[b, a], info.k, base) for a, b in zip(u, v)])
        # 넉넉히 잡으면 앞면의 위쪽 띠가 섞여 평균이 카메라 쪽으로 끌려온다. 4 mm로 잡았을 때 4 mm 어긋났다.
        top = points[np.abs(points[:, 2] - CUBE) < 0.001]
        truth = poses[s].position
        error = top.mean(axis=0) - [truth.x, truth.y, truth.z + CUBE / 2]
        rows.append([x, y, yaw, len(points), len(top), *(round(1000 * e, 2) for e in error),
                     round(1000 * float(np.linalg.norm(error)), 2)])
        print(f"({x:.2f}, {y:.2f}) 빨간 픽셀 {len(points)}, 윗면 {len(top)}, 오차 {rows[-1][5:8]} mm", flush=True)

    with open(args.out, "w", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(["cube_x", "cube_y", "cube_yaw", "red_pixels", "top_pixels",
                         "error_x_mm", "error_y_mm", "error_z_mm", "error_mm"])
        writer.writerows(rows)
    worst = max(r[8] for r in rows)
    print(f"가장 큰 오차 {worst} mm (기준 {1000 * LIMIT:.0f} mm)")
    return worst > 1000 * LIMIT


if __name__ == "__main__":
    sys.exit(main())
