#!/usr/bin/env python3
"""결과 기록과 이어서 실행. 실험 관리자에서 import하거나 명령으로 쓴다.

    python3 experiment_log.py status              # 진행 상황
    python3 experiment_log.py next --controller A # 다음에 할 실행
    python3 experiment_log.py check               # 결과 파일 점검

실험 관리자에서:

    log = ExperimentLog()
    for run in log.pending(controller="A"):
        started = now()
        outcome = run_one(run)               # 직접 만들 부분
        log.record(run, started_at=started, code_version=git_hash, **outcome)
"""
import argparse
import csv
import os
import sys
from collections import Counter
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
FAILURE_REASONS = {
    "planning_failed": "경로 계획 실패",
    "grasp_failed": "못 잡음",
    "dropped": "떨어뜨림",
    "timeout": "시간 초과",
}
# R의 재시도는 0으로 적는다. 다시 집더라도 규칙이 아니라 학습한 동작 안에서 일어나 셀 수 없다. [추측]
MAX_RETRIES = {"A": 0, "B": 0, "C": 2, "D": 2, "R": 0}
COPIED = ["run_id", "condition", "controller", "pose_source", "trial", "seed",
          "push_distance_cm", "push_direction_deg", "friction_coeff"]
FIELDS = COPIED + ["status", "success", "task_time_s", "retry_count",
                   "failure_reason", "time_limit_s", "started_at", "ended_at",
                   "code_version", "note"]


def now():
    return datetime.now().astimezone().isoformat(timespec="seconds")


def read_csv(path):
    with open(path, newline="", encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def positive(value):
    try:
        return 0 < float(value) < float("inf")
    except (TypeError, ValueError):
        return False


def row_errors(row):
    """결과 한 행의 규칙 위반을 문장 목록으로 돌려준다."""
    if row.get("status") == "invalid":
        return [] if row.get("note") else ["invalid면 note에 이유가 필요함"]
    if row.get("status") != "completed":
        return ["status는 completed 또는 invalid"]
    errors = []
    if row["success"] not in ("0", "1"):
        errors.append("success는 0 또는 1")
    if row["success"] == "1" and row["failure_reason"]:
        errors.append("성공이면 failure_reason은 빈 값")
    if row["success"] == "0" and row["failure_reason"] not in FAILURE_REASONS:
        errors.append("실패면 failure_reason은 " + ", ".join(FAILURE_REASONS) + " 중 하나")
    for field in ("task_time_s", "time_limit_s"):
        if not positive(row[field]):
            errors.append(f"{field}는 0보다 큰 숫자")
    limit = MAX_RETRIES.get(row["controller"], 0)
    if row["retry_count"] not in [str(n) for n in range(limit + 1)]:
        errors.append(f"제어기 {row['controller']}의 retry_count는 0~{limit}")
    if not row["code_version"]:
        errors.append("code_version이 비어 있음")
    return errors


class ExperimentLog:
    def __init__(self, run_list=HERE / "run_list.csv", results=HERE / "results.csv"):
        self.runs = read_csv(run_list)
        self.by_id = {r["run_id"]: r for r in self.runs}
        self.path = Path(results)

    def rows(self):
        if not self.path.exists():
            return []
        rows = read_csv(self.path)
        # 정전 등으로 잘린 마지막 줄은 끝난 실행으로 세지 않는다
        if rows and not self.path.read_bytes().endswith(b"\n"):
            rows.pop()
        return rows

    def done(self):
        return {r["run_id"] for r in self.rows() if r["status"] == "completed"}

    def pending(self, controller=None, condition=None, include_tbd=False, pose_source=None):
        done = self.done()
        return [r for r in self.runs
                if r["run_id"] not in done
                and (controller is None or r["controller"] == controller)
                and (condition is None or r["condition"] == condition)
                and (pose_source is None or r["pose_source"] == pose_source)
                and (include_tbd or r["friction_status"] != "TBD")]

    def record(self, run, *, status="completed", success="", task_time_s="",
               retry_count="", failure_reason="", time_limit_s="", started_at="",
               ended_at=None, code_version="", note=""):
        """실행 하나가 끝날 때마다 한 행을 붙이고 디스크까지 쓴다."""
        if run["friction_status"] == "TBD":
            raise ValueError(f"{run['run_id']}: 마찰 계수가 아직 정해지지 않음")
        if isinstance(success, bool):
            success = int(success)
        row = {k: run[k] for k in COPIED}
        row.update(status=status, success=success, task_time_s=task_time_s,
                   retry_count=retry_count, failure_reason=failure_reason or "",
                   time_limit_s=time_limit_s, started_at=started_at,
                   ended_at=ended_at or now(), code_version=code_version, note=note)
        # 줄바꿈이 들어가면 잘린 줄 판정이 흐려지므로 한 줄로 만든다
        row = {k: " ".join(str(v).split()) for k, v in row.items()}
        errors = row_errors(row)
        if errors:
            raise ValueError(f"{run['run_id']}: " + "; ".join(errors))
        if status == "completed" and run["run_id"] in self.done():
            raise ValueError(f"{run['run_id']}: 이미 완료된 실행")
        self._repair_tail()
        self._check_header()
        new = not self.path.exists() or self.path.stat().st_size == 0
        with open(self.path, "a", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, FIELDS, lineterminator="\n")
            if new:
                writer.writeheader()
            writer.writerow(row)
            f.flush()
            os.fsync(f.fileno())

    def _check_header(self):
        """열이 다른 옛 파일에 이어 쓰면 값이 한 칸씩 밀리므로 막는다."""
        if self.path.exists() and self.path.stat().st_size:
            with open(self.path, newline="", encoding="utf-8-sig") as f:
                if next(csv.reader(f)) != FIELDS:
                    raise ValueError(f"{self.path}: 열이 지금 양식과 다름. 다른 결과 파일을 쓰세요")

    def _repair_tail(self):
        """잘린 마지막 줄을 results.csv.torn으로 옮긴다."""
        if not self.path.exists():
            return
        data = self.path.read_bytes()
        if not data or data.endswith(b"\n"):
            return
        keep = data.rfind(b"\n") + 1
        with open(str(self.path) + ".torn", "ab") as f:
            f.write(data[keep:] + b"\n")
        with open(self.path, "r+b") as f:
            f.truncate(keep)

    def check(self):
        """(오류, 주의) 목록."""
        errors, warnings = [], []
        rows = self.rows()
        completed = [r for r in rows if r["status"] == "completed"]
        for run_id, n in Counter(r["run_id"] for r in completed).items():
            if n > 1:
                errors.append(f"{run_id}: 완료 행이 {n}개")
        extra = 0
        for r in rows:
            errors += [f"{r['run_id']}: {e}" for e in row_errors(r)]
            run = self.by_id.get(r["run_id"])
            if run is None:
                extra += 1
                continue
            for k in COPIED:
                if r.get(k) != run[k]:
                    errors.append(f"{r['run_id']}: {k}가 실행 목록과 다름 "
                                  f"(결과 {r.get(k) or '빈 값'}, 목록 {run[k] or '빈 값'})")
        if extra:
            warnings.append(f"현재 실행 목록에 없는 결과 {extra}행. 30회로 줄였다면 31회차 이후이므로 분석에서 뺀다")
        for field, why in (("code_version", "제어기 차이인지 코드 수정 효과인지 구분할 수 없다"),
                           ("time_limit_s", "시간 초과 기준이 달라 성공률을 바로 비교할 수 없다")):
            values = sorted({r[field] for r in completed})
            if len(values) > 1:
                warnings.append(f"{field}가 여러 값({', '.join(values)}). {why}")
        invalid = sum(r["status"] == "invalid" for r in rows)
        if invalid:
            warnings.append(f"무효 실행 {invalid}행. 이유가 특정 제어기나 조건에 몰리지 않는지 확인")
        return errors, warnings


def main():
    p = argparse.ArgumentParser(description="실험 진행 상황과 결과 점검")
    p.add_argument("command", choices=["status", "next", "check"])
    p.add_argument("--controller", choices=list(MAX_RETRIES))
    p.add_argument("--condition")
    p.add_argument("--run-list", type=Path, default=HERE / "run_list.csv")
    p.add_argument("--results", type=Path, default=HERE / "results.csv")
    args = p.parse_args()
    log = ExperimentLog(args.run_list, args.results)

    if args.command == "status":
        done = log.done()
        total, finished = Counter(), Counter()
        for r in log.runs:
            key = (r["condition"], r["controller"], r["pose_source"])
            total[key] += 1
            finished[key] += r["run_id"] in done
        print(f"완료 {sum(finished.values())} / {len(log.runs)}")
        columns = [c for c in ((c, source) for source in ("camera", "sim") for c in MAX_RETRIES)
                   if any(key[1:] == c for key in total)]
        print(f"{'condition':<12}" + "".join(f"{c + ('-sim' if s == 'sim' else ''):>9}" for c, s in columns))
        for cond in dict.fromkeys(r["condition"] for r in log.runs):
            cells = "".join(f"{finished[(cond, *c)]:>5}/{total[(cond, *c)]:<3}" if total[(cond, *c)]
                            else f"{'-':>9}" for c in columns)
            tbd = any(r["friction_status"] == "TBD" for r in log.runs if r["condition"] == cond)
            print(f"{cond:<12}{cells}" + ("  마찰 계수 미정" if tbd else ""))
    elif args.command == "next":
        pending = log.pending(args.controller, args.condition)
        waiting = len(log.pending(args.controller, args.condition, include_tbd=True)) - len(pending)
        if pending:
            for k, v in pending[0].items():
                print(f"{k}: {v}")
        print(f"실행할 수 있는 남은 실행 {len(pending)}회, 마찰 계수를 기다리는 실행 {waiting}회")
    else:
        errors, warnings = log.check()
        for w in warnings:
            print("주의:", w)
        for e in errors:
            print("오류:", e)
        print(f"결과 {len(log.rows())}행, 오류 {len(errors)}건, 주의 {len(warnings)}건")
        return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
