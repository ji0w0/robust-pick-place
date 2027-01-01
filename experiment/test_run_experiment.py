"""시뮬레이터 없이 확인할 수 있는 부분만 시험한다. python3 -m unittest discover experiment"""
import tempfile
import unittest
from pathlib import Path

import run_experiment as m
from experiment_log import ExperimentLog

ROW = {"success": "1", "in_box": "1", "failure_reason": "", "detail": "", "retries": "0",
       "sim_seconds": "14.2", "time_limit_s": "60"}


class FakeSimulator:
    """script의 값을 차례로 돌려준다. None이면 시뮬레이터가 죽은 것으로 한다."""

    def __init__(self, script):
        self.script, self.starts = list(script), 0

    def start(self):
        self.starts += 1

    def run(self, run):
        row = self.script.pop(0)
        if row is None:
            raise m.Invalid("scene 종료")
        return row


class RunAll(unittest.TestCase):
    def go(self, script, count):
        tmp = Path(self.enterContext(tempfile.TemporaryDirectory()))
        log = ExperimentLog(results=tmp / "r.csv")
        simulator = FakeSimulator(script)
        result = m.run_all(log.pending("A", "none")[:count], simulator, log, tmp / "d.csv", "abc")
        self.assertEqual(log.check()[0], [])
        return result, simulator, log

    def test_crash_restarts_and_repeats_same_run(self):
        result, simulator, log = self.go([ROW, None, ROW, ROW], 3)
        self.assertEqual(result, (3, 3, 1))
        self.assertEqual(simulator.starts, 2)
        self.assertEqual(log.done(), {"none-A-001", "none-A-002", "none-A-003"})

    def test_one_bad_run_does_not_block_the_rest(self):
        result, _, log = self.go([None, None, None, ROW], 2)
        self.assertEqual(result, (1, 1, 3))
        self.assertEqual(log.done(), {"none-A-002"})

    def test_stops_when_nothing_works(self):
        result, _, _ = self.go([None] * 20, 10)
        self.assertEqual(result, (0, 0, m.STOP_AFTER_INVALID))


class Plan(unittest.TestCase):
    def test_counts_match_the_plan(self):
        runs = ExperimentLog().runs
        self.assertEqual(len(runs), 1100)
        self.assertEqual(len({r["run_id"] for r in runs}), 1100)
        sim = {(r["condition"], r["controller"]) for r in runs if r["pose_source"] == "sim"}
        self.assertEqual(sim, {("none", "C"), ("push_5cm", "C")})

    def test_old_result_file_is_not_appended(self):
        path = Path(self.enterContext(tempfile.TemporaryDirectory()), "old.csv")
        path.write_text("run_id,condition\n")
        log = ExperimentLog(results=path)
        with self.assertRaises(ValueError):
            log.record(log.runs[0], status="invalid", note="x")


class Conversion(unittest.TestCase):
    def test_every_runnable_row_converts(self):
        # 위치의 출처가 빠지면 카메라 회차가 조용히 정답 위치로 돌아간다.
        for run in ExperimentLog().runs:
            if run["controller"] != "R":
                self.assertIn(f"pose_source:={run['pose_source']}", m.launch_arguments(run))

    def test_r_is_refused_until_it_exists(self):
        for run in ExperimentLog().runs:
            if run["controller"] == "R":
                with self.assertRaises(ValueError):
                    m.launch_arguments(run)

    def test_push_values(self):
        run = next(r for r in ExperimentLog().runs if r["condition"] == "push_5cm" and r["pose_source"] == "sim")
        arguments = m.launch_arguments(run)
        self.assertIn("push_distance:=0.05", arguments)
        self.assertIn(f"push_direction:={float(run['push_direction_deg'])}", arguments)

    def test_outside_box_is_not_success(self):
        outcome = m.to_outcome({**ROW, "in_box": "0"})
        self.assertFalse(outcome["success"])
        self.assertEqual(outcome["failure_reason"], "dropped")

    def test_dead_move_group_is_found_but_rviz_is_ignored(self):
        log = ("[ERROR] [rviz2-1]: process has died [pid 1, exit code -6]\n"
               "[ERROR] [move_group-4]: process has died [pid 2, exit code -11]\n")
        self.assertEqual(m.died_nodes(log), ["move_group"])


if __name__ == "__main__":
    unittest.main()
