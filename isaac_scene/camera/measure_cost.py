#!/usr/bin/env python3
"""카메라를 껐을 때와 켰을 때의 실행 속도와 GPU 메모리를 잰다. 큐브를 집는 동안 재고, 번갈아 두 번씩 켠다.

    python3 isaac_scene/camera/measure_cost.py --out cost.csv   # 약 5분. 다른 Isaac Sim은 끄고 실행한다.
"""
import argparse
import csv
import os
import re
import statistics
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "experiment"))
from run_experiment import ROS_SETUPS, Simulator, sourced_env  # noqa: E402

DOMAIN = "42"
PICKS = 3

# 시뮬레이션이 흐른 시간과 받은 영상 수를 벽시계와 비교한다. rclpy가 필요해 따로 띄운다.
COUNTER = """
import sys, time, rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image
rclpy.init(); node = rclpy.create_node("measure_cost"); clock = []; count = {"color": 0, "depth": 0}
def on_clock(m): clock.append((time.monotonic(), m.clock.sec + m.clock.nanosec * 1e-9))
def counter(k):
    def add(_): count[k] += 1
    return add
node.create_subscription(Clock, "/clock", on_clock, qos)
for k in count: node.create_subscription(Image, f"camera/{k}/image_raw", counter(k), 10)
try:
    while rclpy.ok(): rclpy.spin_once(node, timeout_sec=0.1)
except BaseException: pass
wall = clock[-1][0] - clock[0][0]
print((clock[-1][1] - clock[0][1]) / wall, count["color"] / wall, count["depth"] / wall, flush=True)
"""


def gpu():
    """(GPU 메모리 [MiB], 사용률 [%]). 화면이 쓰는 몫까지 더한 전체 값이다."""
    out = subprocess.run(["nvidia-smi", "--query-gpu=memory.used,utilization.gpu", "--format=csv,noheader,nounits"],
                         stdout=subprocess.PIPE, text=True, check=True).stdout
    return [float(v) for v in out.split(",")]


def measure(camera, env, log_dir):
    simulator = Simulator(env, log_dir, False, ["--stats", *(["--camera"] if camera else [])])
    samples, stop = [], threading.Event()

    def sample():
        while not stop.wait(1.0):
            samples.append(gpu())

    try:
        simulator.start()
        scene_log = simulator.processes["scene"][1]
        skip = len(re.findall("frame_ms", scene_log.read_text(errors="replace")))
        counter = subprocess.Popen([sys.executable, "-c", COUNTER], env=env, stdout=subprocess.PIPE, text=True)
        thread = threading.Thread(target=sample)
        thread.start()
        out = log_dir / "picks.csv"
        subprocess.run(["ros2", "launch", "pick_moveit", "pick_cube.launch.py", f"csv:={out}", "controller:=C",
                        f"trials:={PICKS}"], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=300)
        stop.set()
        thread.join()
        counter.send_signal(2)
        speed, color, depth = map(float, counter.communicate(timeout=10)[0].split())
        frames = re.findall(r"median ([\d.]+) p95 ([\d.]+)", scene_log.read_text(errors="replace"))[skip + 1:]
        with open(out) as f:
            picks = list(csv.DictReader(f))
    finally:
        stop.set()
        simulator.stop()
    return {
        "camera": int(camera), "real_time_factor": round(speed, 3),
        "frame_ms_median": statistics.median(float(a) for a, _ in frames),
        "frame_ms_p95": statistics.median(float(b) for _, b in frames),
        "gpu_memory_max_mib": round(max(s[0] for s in samples)),
        "gpu_util_mean_pct": round(statistics.mean(s[1] for s in samples)),
        "color_hz": round(color, 1), "depth_hz": round(depth, 1),
        "picks": len(picks), "picks_in_box": sum(p["in_box"] == "1" for p in picks),
    }


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", required=True)
    args = p.parse_args()
    env = sourced_env([*ROS_SETUPS, REPO / "install/local_setup.bash"], {**os.environ, "ROS_DOMAIN_ID": DOMAIN})
    rows = []
    for camera in (False, True, False, True):
        with tempfile.TemporaryDirectory() as tmp:
            rows.append(measure(camera, env, Path(tmp)))
        print(rows[-1], flush=True)
    with open(args.out, "w", newline="") as f:
        writer = csv.DictWriter(f, rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
