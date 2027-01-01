#!/usr/bin/env python3
"""실험 관리자. 장면과 MoveIt을 띄우고, 실행 목록을 차례로 돌려 결과를 CSV에 남긴다.

    python3 experiment/run_experiment.py --controller C --condition none --pose-source sim
    python3 experiment/run_experiment.py --pose-source sim --count 5 --window   # 창을 띄우고 5회만

중간에 멈춰도 같은 명령을 다시 실행하면 남은 것부터 이어서 한다.
시뮬레이터가 죽거나 멈추면 모두 껐다 켜고 그 회차를 다시 한다.
"""
import argparse
import csv
import fcntl
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time
from datetime import datetime
from pathlib import Path

from experiment_log import ExperimentLog, now

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
ROS_SETUPS = [
    "/opt/ros/jazzy/setup.bash",
    os.environ.get("ISAAC_ROS_WS", str(Path.home() / "IsaacSim-ros_workspaces/jazzy_ws")) + "/install/local_setup.bash",
]

# 큐브를 놓는 범위 [m]. 5 cm 밀려도 상자(y < -0.265)에 닿지 않고 팔이 닿는 곳으로 정했다. [추측]
CUBE_X = (0.35, 0.55)
CUBE_Y = (-0.10, 0.20)

RUN_LIMIT = 240.0       # 회차 하나의 벽시계 한도 [s]. 준비 약 90초와 제한 시간 60초보다 넉넉하게 잡음
TRIES_PER_RUN = 3       # 한 회차가 이만큼 무효면 건너뛴다. 하나 때문에 밤새 멈춰 있지 않게 한다
STOP_AFTER_INVALID = 6  # 무효가 이만큼 이어지면 환경 문제로 보고 끝낸다


class Invalid(Exception):
    """제어기와 무관하게 회차를 끝내지 못함."""


def lerp(limits, u):
    return limits[0] + float(u) * (limits[1] - limits[0])


def launch_arguments(run):
    """실행 목록 한 행을 pick_cube의 인자로 바꾼다. 난수는 목록에 이미 있으므로 뽑지 않는다."""
    if run["controller"] == "R":
        raise ValueError(f"{run['run_id']}: 제어기 R은 아직 없음 (14일차)")
    arguments = {
        "controller": run["controller"],
        "pose_source": run["pose_source"],
        "trials": 1,
        "cube_x": round(lerp(CUBE_X, run["init_u_x"]), 6),
        "cube_y": round(lerp(CUBE_Y, run["init_u_y"]), 6),
        # 큐브는 90도마다 같은 모양이라 -45~45도면 모든 방향을 포함한다.
        "cube_yaw": round(lerp((-math.pi / 4, math.pi / 4), run["init_u_yaw"]), 6),
    }
    kind, friction = run["disturbance"], run["friction_coeff"]
    if kind == "slip":
        arguments.update(disturbance="slip", slip_friction=float(friction))
    elif friction:
        # 조용히 무시하면 CSV에 적힌 마찰과 실제 마찰이 달라진다.
        raise ValueError(f"{run['run_id']}: 미끄러움이 아닌 조건의 마찰 계수는 아직 지원하지 않음")
    elif kind == "push":
        # 재확인보다 먼저 밀어야 B가 대응할 수 있다.
        arguments.update(disturbance="push_approach", push_distance=float(run["push_distance_cm"]) / 100,
                         push_direction=float(run["push_direction_deg"]))
    elif kind == "none":
        arguments.update(disturbance="none")
    else:
        raise ValueError(f"{run['run_id']}: 모르는 방해 {kind}")
    return [f"{k}:={v}" for k, v in arguments.items()]


def to_outcome(row):
    """pick_cube의 CSV 한 행을 ExperimentLog.record의 인자로 바꾼다."""
    success = row["success"] == "1" and row["in_box"] == "1"
    reason, note = row["failure_reason"], row["detail"]
    if row["success"] == "1" and not success:
        # 상태 머신은 목표와의 거리만 본다. 상자 밖이면 놓기에 실패한 것으로 센다.
        reason, note = "dropped", "not_in_box"
    return {
        "success": success, "task_time_s": row["sim_seconds"], "retry_count": row["retries"],
        "failure_reason": "" if success else reason, "time_limit_s": row["time_limit_s"], "note": note,
    }


def died_nodes(launch_log):
    """launch는 노드가 죽어도 계속 떠 있으므로 로그에서 찾는다. RViz는 일부러 띄우지 않는다."""
    names = re.findall(r"\[ERROR\] \[([\w.]+)-\d+\]: process has died", launch_log)
    return [n for n in names if n != "rviz2"]


def stop_group(process):
    """launch가 띄운 노드까지 끝나도록 프로세스 그룹 전체에 보낸다."""
    for sig, wait in ((signal.SIGINT, 15), (signal.SIGTERM, 5), (signal.SIGKILL, 5)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            break
        deadline = time.monotonic() + wait
        while time.monotonic() < deadline:
            process.poll()  # 끝난 자식을 거두지 않으면 그룹이 남아 있는 것으로 보인다
            try:
                os.killpg(process.pid, 0)
            except ProcessLookupError:
                return
            time.sleep(0.1)
    process.poll()


class Simulator:
    """Isaac Sim 장면과 MoveIt. 상태가 의심스러우면 고치지 않고 통째로 다시 켠다."""

    def __init__(self, env, log_dir, window, scene_args=(), vision=False, video=False):
        self.env, self.log_dir, self.window, self.scene_args = env, log_dir, window, scene_args
        self.vision, self.video = vision, video
        self.processes = {}
        self.starts = 0

    def _spawn(self, name, command, env):
        path = self.log_dir / f"{name}_{self.starts}.log"
        with open(path, "wb") as f:
            process = subprocess.Popen(command, stdout=f, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                       env=env, cwd=REPO, start_new_session=True)
        self.processes[name] = (process, path)

    def _wait_log(self, name, texts, limit):
        process, path = self.processes[name]
        deadline = time.monotonic() + limit
        while time.monotonic() < deadline:
            log = path.read_text(errors="replace")
            if all(t in log for t in texts):
                return
            if process.poll() is not None:
                break
            time.sleep(0.5)
        raise Invalid(f"{name}이 켜지지 않음 ({path})")

    def start(self):
        self.stop()
        self.starts += 1
        self._spawn("scene", ["isaac_scene/run_scene.sh", *([] if self.window else ["--headless"]),
                              *self.scene_args], self.env)
        self._wait_log("scene", ["pick_scene ready"], 300)
        if self.vision:
            self._spawn("vision", ["ros2", "run", "cube_vision", "cube_detector"], self.env)
            # 첫 판정이 나왔으면 영상 두 개와 카메라 자리를 모두 받은 것이다.
            self._wait_log("vision", ["윗면의"], 60)
        # 예제 launch는 RViz를 항상 띄운다. 화면을 알려 주지 않으면 RViz만 바로 끝난다.
        env = {k: v for k, v in self.env.items() if k not in ("DISPLAY", "WAYLAND_DISPLAY")}
        self._spawn("moveit", ["ros2", "launch", "isaac_moveit", "isaac_moveit.launch.xml"], env)
        self._wait_log("moveit", ["You can start planning now", "activated panda_arm_controller"], 120)

    def problem(self):
        """죽은 것이 있으면 이름, 없으면 None."""
        for name, (process, _) in self.processes.items():
            if process.poll() is not None:
                return f"{name} 종료"
        dead = died_nodes(self.processes["moveit"][1].read_text(errors="replace"))
        return f"{', '.join(dead)} 종료" if dead else None

    def stop(self):
        for process, _ in reversed(self.processes.values()):
            stop_group(process)
        self.processes = {}

    def _record(self, run, log):
        folder = self.log_dir / "video"
        folder.mkdir(exist_ok=True)
        label = f"{run['condition']}  {run['controller']}  #{run['trial']}"
        return subprocess.Popen(
            ["/usr/bin/python3", HERE / "record_camera.py", "--out", folder / f"{run['run_id']}.webm", "--label", label],
            stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, env=self.env, start_new_session=True)

    def run(self, run):
        """회차 하나를 실행하고 pick_cube가 쓴 행을 돌려준다."""
        log_path = self.log_dir / "pick_cube.log"
        with tempfile.TemporaryDirectory() as tmp, open(log_path, "a") as log:
            out = Path(tmp, "run.csv")
            log.write(f"===== {run['run_id']} {now()}\n")
            log.flush()
            start_of_log = log.tell()
            recorder = self._record(run, log) if self.video else None
            process = subprocess.Popen(
                ["ros2", "launch", "pick_moveit", "pick_cube.launch.py", f"csv:={out}", *launch_arguments(run)],
                stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, env=self.env, start_new_session=True)
            try:
                deadline = time.monotonic() + RUN_LIMIT
                while process.poll() is None:
                    if time.monotonic() > deadline:
                        raise Invalid(f"{RUN_LIMIT:.0f}초 안에 끝나지 않음")
                    if problem := self.problem():
                        raise Invalid(problem)
                    time.sleep(0.2)
            finally:
                stop_group(process)
                if recorder:
                    stop_group(recorder)
            # move_group이 죽으면 경로 계획 실패로 기록된다. 제어기의 실패로 세기 전에 확인한다.
            if problem := self.problem():
                raise Invalid(problem)
            rows = []
            if out.exists():
                with open(out, newline="") as f:
                    rows = list(csv.DictReader(f))
            if len(rows) != 1:
                with open(log_path, errors="replace") as f:
                    f.seek(start_of_log)
                    errors = re.findall(r"\[ERROR\] \[[\d.]+\] \[pick_cube\]: (.*)", f.read())
                raise Invalid(errors[-1] if errors else "pick_cube가 결과를 남기지 않음")
            return rows[0]


def append_detail(path, run, row):
    """놓은 위치 오차처럼 results.csv에 없는 측정값. 분석할 때 run_id로 잇는다."""
    new = not path.exists()
    with open(path, "a", newline="") as f:
        writer = csv.DictWriter(f, ["run_id", *row], lineterminator="\n")
        if new:
            writer.writeheader()
        writer.writerow({"run_id": run["run_id"], **row})


def run_all(runs, simulator, log, detail_path, code_version):
    """(완료, 성공, 무효) 횟수. simulator는 테스트에서 가짜로 바꿀 수 있다."""
    completed = succeeded = invalid = streak = 0
    ready = False
    for i, run in enumerate(runs, 1):
        for attempt in range(1, TRIES_PER_RUN + 1):
            started = now()
            try:
                if not ready:
                    simulator.start()
                    ready = True
                    started = now()
                row = simulator.run(run)
            except Invalid as e:
                ready = False  # 어디까지 망가졌는지 모르므로 다시 켠다
                invalid += 1
                streak += 1
                log.record(run, status="invalid", started_at=started, code_version=code_version, note=str(e))
                print(f"[{i}/{len(runs)}] {run['run_id']} 무효 ({attempt}번째): {e}", flush=True)
                if streak >= STOP_AFTER_INVALID:
                    print(f"무효가 {streak}번 이어져 끝냅니다. 로그를 확인하세요.", flush=True)
                    return completed, succeeded, invalid
                continue
            streak = 0
            outcome = to_outcome(row)
            append_detail(detail_path, run, row)
            log.record(run, started_at=started, code_version=code_version, **outcome)
            completed += 1
            succeeded += outcome["success"]
            text = "성공" if outcome["success"] else f"실패 {outcome['failure_reason']} {outcome['note']}"
            print(f"[{i}/{len(runs)}] {run['run_id']} {text} {outcome['task_time_s']}초 "
                  f"(지금까지 {succeeded}/{completed})", flush=True)
            break
    return completed, succeeded, invalid


def sourced_env(setups, base):
    script = "".join(f"source '{s}' && " for s in setups) + "env -0"
    out = subprocess.run(["bash", "-c", script], env=base, stdout=subprocess.PIPE, check=True).stdout.decode()
    return dict(item.split("=", 1) for item in out.split("\0") if "=" in item)


def code_version():
    def git(*a):
        return subprocess.run(["git", *a], cwd=REPO, stdout=subprocess.PIPE, text=True, check=True).stdout.strip()
    dirty = git("status", "--porcelain", "--untracked-files=no", "--", ".", ":!experiment/results*.csv", ":!*.md")
    return git("rev-parse", "--short", "HEAD") + ("-dirty" if dirty else "")


def main():
    p = argparse.ArgumentParser(description="실험 관리자")
    p.add_argument("--controller", choices=["A", "B", "C", "D", "R"])
    p.add_argument("--condition")
    p.add_argument("--pose-source", choices=["camera", "sim"])
    p.add_argument("--count", type=int, help="이번에 실행할 최대 횟수")
    p.add_argument("--results", type=Path, default=Path("results.csv"), help="상대 경로는 experiment/ 기준")
    p.add_argument("--run-list", type=Path, default=HERE / "run_list.csv")
    p.add_argument("--window", action="store_true", help="Isaac Sim 창을 띄운다")
    p.add_argument("--video", action="store_true", help="회차마다 고정 카메라 영상을 로그 폴더에 남긴다")
    p.add_argument("--domain-id", type=int, default=42, help="열려 있는 다른 장면과 섞이지 않게 따로 쓴다")
    args = p.parse_args()

    results = HERE / args.results
    log = ExperimentLog(args.run_list, results)
    runs = log.pending(args.controller, args.condition, pose_source=args.pose_source)[:args.count]
    if not runs:
        print("남은 실행이 없습니다.")
        return 0
    try:
        for run in runs:
            launch_arguments(run)  # 잘못된 행은 시뮬레이터를 켜기 전에 알린다
    except ValueError as e:
        sys.exit(str(e))

    # 두 관리자가 같은 파일에 쓰거나 같은 로봇을 움직이면 결과를 믿을 수 없다.
    lock = open(Path(tempfile.gettempdir(), f"run_experiment_{args.domain_id}.lock"), "w")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        sys.exit("실험 관리자가 이미 실행 중입니다.")

    base = {**os.environ, "ROS_DOMAIN_ID": str(args.domain_id)}
    env = sourced_env(ROS_SETUPS, base)
    nodes = subprocess.run(["ros2", "node", "list", "--no-daemon", "--spin-time", "3"], env=env,
                           stdout=subprocess.PIPE, text=True, check=True).stdout.split()
    if {"/pick_scene", "/move_group"} & set(nodes):
        sys.exit(f"ROS_DOMAIN_ID {args.domain_id}에 장면이나 MoveIt이 이미 떠 있습니다. 끄고 다시 실행하세요.")
    # 기록하는 커밋과 실제로 도는 실행 파일이 어긋나지 않도록 매번 빌드한다.
    subprocess.run(["colcon", "build", "--packages-select", "pick_moveit", "cube_vision"], cwd=REPO, env=env, check=True,
                   stdout=subprocess.DEVNULL)
    env = sourced_env([*ROS_SETUPS, REPO / "install/local_setup.bash"], base)

    if shutil.which("gnome-session-inhibit"):
        # 입력이 없으면 PC가 절전으로 들어가 실험이 멈출 수 있다. 이 프로그램이 끝나면 함께 풀린다.
        subprocess.Popen(["gnome-session-inhibit", "--inhibit", "suspend:idle", "--reason", "robot experiment",
                          "tail", f"--pid={os.getpid()}", "-f", "/dev/null"],
                         stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    log_dir = HERE / "log" / datetime.now().strftime("%Y%m%d_%H%M%S")
    log_dir.mkdir(parents=True)
    version = code_version()
    print(f"{len(runs)}회 실행, 코드 {version}, 결과 {results}, 로그 {log_dir}", flush=True)

    signal.signal(signal.SIGTERM, lambda *_: sys.exit("중단됨"))  # finally를 거쳐 시뮬레이터까지 끈다
    # 정답 위치로 돌리는 회차에서도 카메라를 켠다. 그래야 위치의 출처 말고는 같은 조건이다.
    simulator = Simulator(env, log_dir, args.window, ["--camera"], vision=True, video=args.video)
    start = time.monotonic()
    try:
        completed, succeeded, invalid = run_all(
            runs, simulator, log, results.with_name(results.stem + "_detail.csv"), version)
    except KeyboardInterrupt:
        sys.exit("중단됨. 같은 명령으로 이어서 할 수 있습니다.")
    finally:
        simulator.stop()
    minutes = (time.monotonic() - start) / 60
    print(f"완료 {completed}/{len(runs)}, 성공 {succeeded}, 무효 {invalid}, {minutes:.1f}분", flush=True)
    return 0 if completed == len(runs) else 1


if __name__ == "__main__":
    sys.exit(main())
