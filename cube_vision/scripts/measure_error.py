#!/usr/bin/env python3
"""카메라로 구한 큐브 위치(/camera/cube_pose)를 시뮬레이터의 정답(/cube_pose)과 비교한다.

    isaac_scene/run_scene.sh --headless --camera        # 장면과 cube_detector가 떠 있어야 한다
    ros2 run cube_vision cube_detector
    python3 cube_vision/scripts/measure_error.py places --out places.csv   # 큐브를 여러 곳에 놓고 잰다. 약 1분
    python3 cube_vision/scripts/measure_error.py picks --out picks.csv     # 켜 둔 채 pick_cube를 실행하고, 끝나면 Ctrl+C
"""
import argparse
import bisect
import csv
import math
import random
import re
import statistics
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rcl_interfaces.msg import Log
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import CameraInfo

LIMIT_MM = 5.0  # 상태 머신의 위치 재확인 기준(recheck_tolerance)
# 영상에는 적힌 시각보다 한 프레임 앞선 장면이 담겨 있다(9일차 측정). 움직이는 큐브를 비교할 때 필요하다.
IMAGE_DELAY = 1 / 60
CUBE_X, CUBE_Y = (0.35, 0.55), (-0.10, 0.20)  # run_experiment.py가 큐브를 놓는 범위
FRAMES = 10  # 한 자리에서 재는 영상 수. 멈춘 장면이라 많이 모아도 거의 같은 값이다


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Recorder:
    def __init__(self, node):
        self.truth, self.found, self.frames = [], {}, []
        self.state, self.trial = "idle", 0
        node.create_subscription(PoseStamped, "cube_pose", self.on_truth, 50)
        node.create_subscription(PoseStamped, "camera/cube_pose", self.on_found, 50)
        # 영상과 함께 나오는 작은 토픽. 위치가 나오지 않은 영상까지 세기 위해 받는다.
        node.create_subscription(CameraInfo, "camera/camera_info", self.on_frame, 50)
        node.create_subscription(Log, "/rosout", self.on_log, 100)

    def on_truth(self, m):
        self.truth.append((seconds(m.header.stamp), m.pose))

    def on_found(self, m):
        # 영상 시각은 마지막 자리가 다를 수 있어 0.1 ms로 반올림해 짝을 맞춘다.
        self.found[round(seconds(m.header.stamp), 4)] = m.pose

    def on_frame(self, m):
        self.frames.append((seconds(m.header.stamp), self.trial, self.state))

    def on_log(self, m):
        # "[1]   3.20 s  approach -> recheck"
        change = re.search(r"\[\d+\] +[\d.]+ s +(\w+) -> (\w+)", m.msg)
        if m.name == "pick_cube" and change:
            self.trial += change[1] == "idle"
            self.state = change[2]

    def rows(self):
        """영상 한 장이 한 행. 정답과 시각을 맞추지 못한 영상은 뺀다."""
        times = [t for t, _ in self.truth]
        out = []
        for stamp, trial, state in self.frames:
            i = bisect.bisect_left(times, stamp - IMAGE_DELAY - 0.002)
            if i == len(times) or abs(times[i] - (stamp - IMAGE_DELAY)) > 0.002:
                continue
            truth = self.truth[i][1]
            row = {"trial": trial, "time": f"{stamp:.3f}", "state": state,
                   **{f"true_{a}": f"{getattr(truth.position, a):.5f}" for a in "xyz"},
                   "found": 0, "error_x_mm": "", "error_y_mm": "", "error_z_mm": "", "error_mm": "", "error_yaw_deg": ""}
            found = self.found.get(round(stamp, 4))
            if found:
                e = [1000 * (getattr(found.position, a) - getattr(truth.position, a)) for a in "xyz"]
                turn = math.degrees(math.remainder(yaw(found.orientation) - yaw(truth.orientation), math.pi / 2))
                row.update(found=1, error_x_mm=f"{e[0]:.3f}", error_y_mm=f"{e[1]:.3f}", error_z_mm=f"{e[2]:.3f}",
                           error_mm=f"{math.hypot(*e):.3f}", error_yaw_deg=f"{turn:.2f}")
            out.append(row)
        return out


def summarize(label, rows):
    errors = sorted(float(r["error_mm"]) for r in rows if r["found"])
    text = f"{label:<12} 영상 {len(rows):4d}, 위치가 나온 영상 {len(errors):4d} ({100 * len(errors) / len(rows):3.0f}%)"
    if errors:
        turns = [abs(float(r["error_yaw_deg"])) for r in rows if r["found"]]
        text += (f", 오차 중앙값 {statistics.median(errors):.2f} 최대 {errors[-1]:.2f} mm, "
                 f"{LIMIT_MM:.0f} mm 넘음 {sum(e > LIMIT_MM for e in errors)}, 방향 오차 최대 {max(turns):.1f}도")
    print(text, flush=True)


def places(node, recorder, count):
    publisher = node.create_publisher(PoseStamped, "set_cube_pose", 1)
    rng = random.Random(10)  # 다시 재도 같은 자리가 나오게 한다
    spots = [(rng.uniform(*CUBE_X), rng.uniform(*CUBE_Y), rng.uniform(-math.pi / 4, math.pi / 4)) for _ in range(count)]
    # 놓았는지 확인할 때도 위치를 읽으므로 목표 상자 안도 잰다.
    spots += [(0.50 + dx, -0.35 + dy, a) for dx, dy, a in
              ((0, 0, 0), (0.04, 0.04, 0), (-0.04, 0.04, 0), (0.04, -0.04, 0), (-0.04, -0.04, 0), (0, 0, 0.6))]
    rows = []
    for i, (x, y, angle) in enumerate(spots, 1):
        m = PoseStamped()
        m.header.frame_id = "panda_link0"
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, 0.025
        m.pose.orientation.w, m.pose.orientation.z = math.cos(angle / 2), math.sin(angle / 2)
        publisher.publish(m)
        spin(node, 0.5)  # 옮겨진 뒤의 영상만 쓴다
        recorder.frames.clear()  # 정답은 지우지 않는다. 영상에는 조금 전 장면이 담겨 있어 앞선 값이 필요하다
        recorder.trial, recorder.state = i, "box" if y < -0.2 else "table"
        deadline = time.monotonic() + 3.0
        while len(recorder.frames) < FRAMES + 2 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        spin(node, 0.1)  # 마지막 영상의 계산이 끝나기를 기다린다
        here = recorder.rows()[:FRAMES]
        if len(here) < FRAMES:
            sys.exit(f"{i}번째 자리에서 영상이나 정답이 모자람. 장면을 --camera로 켰는지 확인하세요.")
        if math.hypot(float(here[-1]["true_x"]) - x, float(here[-1]["true_y"]) - y) > 0.002:
            sys.exit(f"{i}번째 자리로 큐브가 옮겨지지 않음")
        rows += here
    return rows


def spin(node, duration):
    end = time.monotonic() + duration
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.02)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("mode", choices=("places", "picks"))
    p.add_argument("--out", required=True)
    p.add_argument("--count", type=int, default=50, help="places에서 테이블 위에 놓는 횟수")
    args = p.parse_args()

    rclpy.init()
    node = rclpy.create_node("measure_error")
    recorder = Recorder(node)
    if args.mode == "places":
        spin(node, 2.0)
        rows = places(node, recorder, args.count)
    else:
        try:
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.1)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        rows = [r for r in recorder.rows() if r["state"] != "idle"]
    if not rows:
        sys.exit("기록된 영상이 없음")
    with open(args.out, "w", newline="") as f:
        writer = csv.DictWriter(f, rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    for state in dict.fromkeys(r["state"] for r in rows):
        summarize(state, [r for r in rows if r["state"] == state])
    summarize("전체", rows)


if __name__ == "__main__":
    main()
