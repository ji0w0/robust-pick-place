#!/usr/bin/env python3
"""큐브를 집는 동안의 관절 각도, 큐브 위치, 상태 머신의 상태를 CSV에 적는다. compare_views.py가 다시 쓴다.

    python3 isaac_scene/camera/record_motion.py --out motion.csv   # 켜 둔 채 pick_cube를 실행하고, 끝나면 Ctrl+C

시뮬레이터 안이 아니라 밖에서 적는다. 그래야 실험할 때와 똑같은 장면과 제어기의 움직임이 남는다.
"""
import argparse
import csv
import re

import rclpy
from geometry_msgs.msg import PoseStamped
from rcl_interfaces.msg import Log
from sensor_msgs.msg import JointState

SAMPLE_HZ = 5  # 가리는 정도를 보는 데는 충분하다. 회차가 약 10초라 50장쯤 된다.


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", required=True)
    args = p.parse_args()

    rclpy.init()
    node = rclpy.create_node("record_motion")
    latest = {"state": "idle", "trial": 0}

    def on_log(message):
        # "[1]   3.20 s  approach -> recheck"
        found = re.search(r"\[\d+\] +[\d.]+ s +(\w+) -> (\w+)", message.msg)
        if message.name == "pick_cube" and found:
            latest["trial"] += found[1] == "idle"
            latest["state"] = found[2]

    node.create_subscription(Log, "/rosout", on_log, 100)
    node.create_subscription(PoseStamped, "cube_pose", lambda m: latest.update(cube=m), 10)
    node.create_subscription(JointState, "isaac_joint_states", lambda m: latest.update(joints=m), 10)

    with open(args.out, "w", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        names = None
        sampled = -1.0
        try:
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.1)
                if "cube" not in latest or "joints" not in latest or latest["state"] == "idle":
                    continue
                stamp = latest["cube"].header.stamp
                now = stamp.sec + stamp.nanosec * 1e-9
                if now - sampled < 1 / SAMPLE_HZ:
                    continue
                sampled = now
                joints, pose = latest["joints"], latest["cube"].pose
                if names is None:
                    names = list(joints.name)
                    writer.writerow(["trial", "time", "state", "cube_x", "cube_y", "cube_z",
                                     "cube_qw", "cube_qx", "cube_qy", "cube_qz", *names])
                by_name = dict(zip(joints.name, joints.position))
                q = pose.orientation
                values = [pose.position.x, pose.position.y, pose.position.z, q.w, q.x, q.y, q.z,
                          *(by_name[n] for n in names)]
                writer.writerow([latest["trial"], f"{now:.3f}", latest["state"], *(f"{v:.5f}" for v in values)])
                f.flush()
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            pass


if __name__ == "__main__":
    main()
