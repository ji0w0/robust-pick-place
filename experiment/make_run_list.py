#!/usr/bin/env python3
"""conditions.csv를 읽어 실행 목록 run_list.csv를 만든다. 표준 라이브러리만 사용.

    python3 make_run_list.py              # 7조건 x 3제어기 x 50회 = 1,050행
    python3 make_run_list.py --trials 30  # 630행. 50회 목록의 앞 30회와 같다
"""
import argparse
import csv
import os
import random
from pathlib import Path

HERE = Path(__file__).resolve().parent
CONTROLLERS = ("A", "B", "C")
BASE_SEED = 20270000  # 실험을 시작한 뒤에는 바꾸지 않는다

FIELDS = [
    "run_order", "run_id", "condition", "controller", "trial", "seed",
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


def build(conditions, trials, base_seed=BASE_SEED):
    rows = []
    for trial in range(1, trials + 1):
        seed = base_seed + trial  # 회차에만 의존하므로 모든 제어기와 조건이 공유한다
        values = trial_values(seed)
        for cond in conditions:
            for controller in CONTROLLERS:
                row = {
                    "run_order": len(rows) + 1,
                    "run_id": f"{cond['condition']}-{controller}-{trial:03d}",
                    "condition": cond["condition"],
                    "controller": controller,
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
    p.add_argument("--conditions", type=Path, default=HERE / "conditions.csv")
    p.add_argument("--out", type=Path, default=HERE / "run_list.csv")
    args = p.parse_args()
    if args.trials < 1:
        p.error("--trials는 1 이상이어야 합니다")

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

    rows = build(conditions, args.trials)
    tmp = args.out.with_suffix(".tmp")
    with open(tmp, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, FIELDS, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    os.replace(tmp, args.out)

    print(f"{args.out}: {len(rows)}행 "
          f"({len(conditions)}조건 x {len(CONTROLLERS)}제어기 x {args.trials}회)")
    tbd = sorted({r["condition"] for r in rows if r["friction_status"] == "TBD"})
    if tbd:
        print("마찰 계수가 비어 있어 아직 실행할 수 없는 조건: " + ", ".join(tbd))


if __name__ == "__main__":
    main()
