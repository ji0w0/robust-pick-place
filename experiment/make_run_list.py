#!/usr/bin/env python3
"""conditions.csv를 읽어 실행 목록 run_list.csv를 만든다. 표준 라이브러리만 사용.

    python3 make_run_list.py              # 본 실험 1100행 (4조건 x 5제어기 x 50회 + 카메라 영향 100회)
    python3 make_run_list.py --trials 30  # 540행. 회차마다 50회 목록과 같은 배치

본 실험과 섞이면 안 되는 예비 실험은 조건 파일, 회차 번호, 출력 파일을 따로 준다.

    python3 make_run_list.py --conditions slip/sweep_conditions.csv --controllers A \
        --pose-source sim --first-trial 51 --trials 4 --out slip/sweep_run_list.csv
"""
import argparse
import csv
import os
import random
from pathlib import Path

HERE = Path(__file__).resolve().parent
CONTROLLERS = ("A", "B", "C", "D", "R")
# 카메라 위치 오차가 성공률을 얼마나 깎는지 보는 비교군. 시뮬레이터의 정답 위치로 C만 한 번 더 한다.
SIM_POSE_RUNS = (("none", "C"), ("push_5cm", "C"))
BASE_SEED = 20270000  # 실험을 시작한 뒤에는 바꾸지 않는다

FIELDS = [
    "run_order", "run_id", "condition", "controller", "pose_source", "trial", "seed",
    "disturbance", "level", "push_distance_cm", "push_direction_deg",
    "friction_coeff", "friction_status", "init_u_x", "init_u_y", "init_u_yaw",
]


def friction_status(cond):
    if cond["friction_coeff"].strip():
        return "set"
    return "TBD" if cond["disturbance"] == "slip" else "default"


def trial_values(seed):
    """시드 하나에서 나오는 난수. 뽑는 순서를 바꾸면 기존 결과와 이어지지 않는다."""
    rng = random.Random(seed)
    u_x, u_y, u_yaw, direction = (rng.random() for _ in range(4))
    return {
        "init_u_x": f"{u_x:.6f}",
        "init_u_y": f"{u_y:.6f}",
        "init_u_yaw": f"{u_yaw:.6f}",
        "push_direction_deg": f"{direction * 360:.3f}",
    }


def build(conditions, trials, controllers=CONTROLLERS, pose_source="camera", first_trial=1,
          sim_pose_runs=(), base_seed=BASE_SEED):
    known = {c["condition"] for c in conditions}
    if missing := {name for name, _ in sim_pose_runs} - known:
        raise ValueError("조건 파일에 없는 조건: " + ", ".join(sorted(missing)))
    rows = []
    for trial in range(first_trial, first_trial + trials):
        seed = base_seed + trial  # 회차에만 의존하므로 모든 제어기와 조건이 공유한다
        values = trial_values(seed)
        for cond in conditions:
            cases = [(c, pose_source) for c in controllers]
            cases += [(c, "sim") for name, c in sim_pose_runs if name == cond["condition"]]
            for controller, source in cases:
                # 위치를 어디서 받았는지가 다르면 다른 실행이다. 번호가 겹치면 하나가 건너뛰어진다.
                tag = "-sim" if source == "sim" else ""
                row = {
                    "run_order": len(rows) + 1,
                    "run_id": f"{cond['condition']}-{controller}{tag}-{trial:03d}",
                    "condition": cond["condition"],
                    "controller": controller,
                    "pose_source": source,
                    "trial": trial,
                    "seed": seed,
                    "disturbance": cond["disturbance"],
                    "level": cond["level"],
                    "push_distance_cm": cond["push_distance_cm"],
                    "friction_coeff": cond["friction_coeff"].strip(),
                    "friction_status": friction_status(cond),
                    **values,
                }
                if cond["disturbance"] != "push":
                    row["push_direction_deg"] = ""
                rows.append(row)
    return rows


def main():
    p = argparse.ArgumentParser(description="실행 목록 CSV 만들기")
    p.add_argument("--trials", type=int, default=50, help="조건과 제어기마다 반복 횟수 (기본 50)")
    p.add_argument("--first-trial", type=int, default=1, help="첫 회차 번호. 본 실험은 1~50을 쓴다")
    p.add_argument("--controllers", nargs="+", choices=CONTROLLERS, help="정하면 카메라 영향 비교군은 뺀다")
    p.add_argument("--pose-source", choices=["camera", "sim"], default="camera",
                   help="큐브 위치를 카메라에서 받는지, 시뮬레이터의 정답을 쓰는지")
    p.add_argument("--conditions", type=Path, default=HERE / "conditions.csv")
    p.add_argument("--out", type=Path, default=HERE / "run_list.csv")
    args = p.parse_args()
    if args.trials < 1 or args.first_trial < 1:
        p.error("--trials와 --first-trial은 1 이상이어야 합니다")

    with open(args.conditions, newline="", encoding="utf-8-sig") as f:
        conditions = list(csv.DictReader(f))
    for cond in conditions:
        if cond["friction_coeff"].strip():
            try:
                ok = 0 <= float(cond["friction_coeff"]) < float("inf")
            except ValueError:
                ok = False
            if not ok:
                p.error(f"{cond['condition']}의 friction_coeff가 0 이상의 숫자가 아닙니다")

    main_plan = args.controllers is None and args.pose_source == "camera"
    rows = build(conditions, args.trials, args.controllers or CONTROLLERS, args.pose_source,
                 args.first_trial, SIM_POSE_RUNS if main_plan else ())
    tmp = args.out.with_suffix(".tmp")
    with open(tmp, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, FIELDS, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    os.replace(tmp, args.out)

    print(f"{args.out}: {len(rows)}행")
    tbd = sorted({r["condition"] for r in rows if r["friction_status"] == "TBD"})
    if tbd:
        print("마찰 계수가 비어 있어 아직 실행할 수 없는 조건: " + ", ".join(tbd))


if __name__ == "__main__":
    main()
