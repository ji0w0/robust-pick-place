#!/usr/bin/env python3
"""방해마다 pick_cube를 실행하고, 기록된 결과가 미리 적어 둔 예상과 같은지 확인한다.

    python3 pick_moveit/scripts/check_disturbances.py --trials 4 --out result.csv
    python3 pick_moveit/scripts/check_disturbances.py --only push_approach:B

pick_scene.py와 isaac_moveit.launch.xml이 먼저 떠 있어야 한다. 동작 점검용이고, 성공률 실험이 아니다.
"""
import argparse
import csv
import subprocess
import sys
import tempfile
from collections import Counter
from pathlib import Path

# 밀린 큐브를 빈손으로 지나치거나(not_held), 손가락으로 누른다(blocked). 둘 다 못 잡은 것이다.
# 처음 예상에는 blocked가 없었다. 첫 실행에서 이 경우가 경로 계획 실패로 잘못 기록되는 것을 찾아 추가했다.
MISSED = ("not_held_after_lift", "blocked_on_descent")

# (방해, 제어기, 예상 결과, 허용하는 detail). 다르면 예상을 고치지 말고 이유부터 찾는다.
CASES = [
    ("none", "A", "success", ("",)),
    ("none", "B", "success", ("",)),
    ("none", "C", "success", ("",)),
    ("push_approach", "A", "grasp_failed", MISSED),
    ("push_approach", "B", "success", ("",)),
    ("push_approach", "C", "success", ("",)),
    ("push_descent", "A", "grasp_failed", MISSED),
    ("push_descent", "B", "grasp_failed", MISSED),
    ("push_descent", "C", "success", ("",)),
    ("slip", "A", "grasp_failed", MISSED),
    ("slip", "C", "grasp_failed", MISSED),
    ("drop", "C", "dropped", ("lost_while_moving",)),
    ("place_away", "C", "dropped", ("outside_place_area",)),
    ("unreachable", "C", "planning_failed", ("no_path",)),
    ("tracker_lost", "C", "timeout", ("trial_timeout",)),
]


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--trials", type=int, default=4, help="4의 배수면 네 방향을 고르게 민다")
    p.add_argument("--only", nargs="*", help="방해 이름 또는 방해:제어기")
    p.add_argument("--out", type=Path, default=Path("disturbances.csv"))
    args = p.parse_args()

    rows, bad = [], 0
    for disturbance, controller, outcome, detail in CASES:
        if args.only and not {disturbance, f"{disturbance}:{controller}"} & set(args.only):
            continue
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp, "run.csv")
            subprocess.run(
                ["ros2", "launch", "pick_moveit", "pick_cube.launch.py", f"disturbance:={disturbance}",
                 f"controller:={controller}", f"trials:={args.trials}", f"csv:={path}"],
                stdout=subprocess.DEVNULL, check=False)
            with open(path, newline="") as f:
                found = list(csv.DictReader(f))
        for row in found:
            seen = "success" if row["success"] == "1" else row["failure_reason"]
            row["expected"] = outcome
            row["as_expected"] = int(seen == outcome and row["detail"] in detail
                                     and row["in_box"] == str(int(outcome == "success")))
        rows += found
        matched = sum(r["as_expected"] for r in found)
        bad += matched != args.trials
        seen = Counter("success" if r["success"] == "1" else f"{r['failure_reason']}/{r['detail']}" for r in found)
        print(f"{disturbance:<14}{controller}  예상 {outcome:<16}일치 {matched}/{args.trials}  {dict(seen)}", flush=True)
        if rows:
            # 중간에 멈춰도 앞의 결과가 남도록 조합마다 다시 쓴다.
            with open(args.out, "w", newline="") as f:
                writer = csv.DictWriter(f, list(rows[0]), lineterminator="\n")
                writer.writeheader()
                writer.writerows(rows)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
