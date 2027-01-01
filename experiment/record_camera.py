#!/usr/bin/env python3
"""고정 카메라의 색 영상을 회차 하나 동안 녹화한다. run_experiment.py --video가 회차마다 켜고 끈다.

    python3 experiment/record_camera.py --out run.webm --label "slip D 051"   # 끝내려면 Ctrl+C

화면을 녹화하지 않는 이유: 창 없이 돌린 바로 그 회차의 장면이 남아야 실패 원인을 볼 수 있다.
창을 띄우고 다시 돌리면 같은 배치라도 결과가 달라질 수 있다.
"""
import argparse
import re
import signal
import sys

import cv2
import numpy as np
import rclpy
from rcl_interfaces.msg import Log
from sensor_msgs.msg import Image

FPS = 30  # 카메라가 내보내는 속도


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", required=True)
    p.add_argument("--label", default="")
    args = p.parse_args()

    rclpy.init()
    node = rclpy.create_node("record_camera")
    state = {"name": None}
    writer = None

    def on_log(message):
        # "[1]   3.20 s  approach -> recheck"
        found = re.search(r"\[\d+\] +[\d.]+ s +\w+ -> (\w+)", message.msg)
        if message.name == "pick_cube" and found:
            state["name"] = found[1]

    def on_image(message):
        nonlocal writer
        if state["name"] is None:
            return  # 준비하는 동안은 빼고 접근부터 적는다.
        rgb = np.frombuffer(message.data, np.uint8).reshape(message.height, message.step)[:, :message.width * 3]
        frame = cv2.cvtColor(rgb.reshape(message.height, message.width, 3), cv2.COLOR_RGB2BGR)
        for color, width in ((0, 0, 0), 4), ((255, 255, 255), 1):
            cv2.putText(frame, f"{args.label}  {state['name']}", (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color,
                        width, cv2.LINE_AA)
        if writer is None:
            writer = cv2.VideoWriter(args.out, cv2.VideoWriter_fourcc(*"VP80"), FPS, (message.width, message.height))
        writer.write(frame)

    node.create_subscription(Log, "/rosout", on_log, 100)
    node.create_subscription(Image, "camera/color/image_raw", on_image, 30)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit())
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if writer is not None:
            writer.release()


if __name__ == "__main__":
    main()
