"""Unit tests for unitree-odom-check."""

import json
import math
from pathlib import Path
import tempfile
import unittest

from unitree_odom_checker.cli import main as cli_main
from unitree_odom_checker.evaluator import evaluate_loop_closure, evaluate_trajectory_pair
from unitree_odom_checker.parsers import PoseSample, load_trajectory


REPO_ROOT = Path(__file__).resolve().parents[1]


class TestUnitreeOdomChecker(unittest.TestCase):
    def test_healthy_tum_pair_passes(self) -> None:
        est = load_trajectory(REPO_ROOT / "examples" / "b2_patrol_est.tum")
        gt = load_trajectory(REPO_ROOT / "examples" / "b2_patrol_gt.tum")
        rep = evaluate_trajectory_pair(est, gt, profile_name="b2-industrial")
        self.assertEqual(rep.status, "PASS")
        self.assertEqual(rep.matched_count, len(est))
        self.assertLess(rep.ate_rmse_m or 99.0, 0.12)

    def test_kitti_3x4_parser_reads_translations(self) -> None:
        poses = load_trajectory(REPO_ROOT / "examples" / "g1_kitti_sample.txt")
        self.assertEqual(len(poses), 5)
        self.assertAlmostEqual(poses[-1].x, 2.0, places=3)
        self.assertAlmostEqual(poses[-1].y, 0.5, places=3)

    def test_csv_teleport_and_drift_rejected(self) -> None:
        poses = load_trajectory(REPO_ROOT / "examples" / "go2_drift_reject.csv")
        rep = evaluate_loop_closure(poses, profile_name="go2-edu")
        self.assertEqual(rep.status, "REJECT")
        self.assertGreater(rep.teleport_spikes, 0)
        self.assertGreater(rep.loop_drift_pct, 3.0)

    def test_non_monotonic_timestamp_rejected(self) -> None:
        poses = [
            PoseSample(0.0, 0.0, 0.0, 0.0),
            PoseSample(1.0, 1.0, 0.0, 0.0),
            PoseSample(0.5, 1.5, 0.0, 0.0),
            PoseSample(2.0, 0.0, 0.0, 0.0),
        ]
        rep = evaluate_loop_closure(poses, profile_name="g1-edu")
        self.assertEqual(rep.status, "REJECT")
        self.assertEqual(rep.non_monotonic_timestamps, 1)

    def test_frame_drop_triggers_warn_and_strict(self) -> None:
        gt = [PoseSample(0.1 * i, 0.1 * i, 0.0, 0.0) for i in range(10)]
        est = [p for idx, p in enumerate(gt) if idx != 5]
        rep = evaluate_trajectory_pair(est, gt, profile_name="go2-edu")
        self.assertEqual(rep.status, "WARN")
        self.assertEqual(rep.dropped_frames, 1)

    def test_high_ate_and_rpe_rejected(self) -> None:
        gt = [PoseSample(float(i), float(i), 0.0, 0.0) for i in range(6)]
        est = [PoseSample(float(i), float(i) + 0.3 * i, 0.0, 0.0) for i in range(6)]
        rep = evaluate_trajectory_pair(est, gt, profile_name="g1-edu")
        self.assertEqual(rep.status, "REJECT")
        self.assertGreater(rep.ate_rmse_m or 0.0, 0.40)

    def test_insufficient_matched_timestamps_rejected(self) -> None:
        gt = [PoseSample(float(i), float(i), 0.0, 0.0) for i in range(4)]
        est = [PoseSample(float(i) + 10.0, float(i), 0.0, 0.0) for i in range(4)]
        rep = evaluate_trajectory_pair(est, gt, profile_name="go2-edu")
        self.assertEqual(rep.status, "REJECT")
        self.assertEqual(rep.matched_count, 0)

    def test_nan_in_tum_file_fails_closed(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            bad = Path(tmp) / "bad.tum"
            bad.write_text("0.0 0.0 0.0 0.0 0 0 0 1\n0.1 nan 0.1 0.0 0 0 0 1\n", encoding="utf-8")
            with self.assertRaises(ValueError):
                load_trajectory(bad)

    def test_unknown_profile_raises(self) -> None:
        with self.assertRaises(ValueError):
            evaluate_loop_closure([PoseSample(0.0, 0, 0, 0), PoseSample(1.0, 1, 0, 0)], profile_name="bad-bot")

    def test_origin_alignment_compensates_constant_offset(self) -> None:
        gt = [PoseSample(float(i), float(i), 0.0, 0.0) for i in range(5)]
        est = [PoseSample(float(i), float(i) + 5.0, -3.0, 0.0) for i in range(5)]
        aligned = evaluate_trajectory_pair(est, gt, profile_name="go2-edu", align_origin=True)
        raw = evaluate_trajectory_pair(est, gt, profile_name="go2-edu", align_origin=False)
        self.assertEqual(aligned.status, "PASS")
        self.assertEqual(raw.status, "REJECT")

    def test_cli_eval_loop_and_json_out(self) -> None:
        est = str(REPO_ROOT / "examples" / "b2_patrol_est.tum")
        gt = str(REPO_ROOT / "examples" / "b2_patrol_gt.tum")
        bad = str(REPO_ROOT / "examples" / "go2_drift_reject.csv")
        with tempfile.TemporaryDirectory() as tmp:
            out_p = Path(tmp) / "eval.json"
            rc = cli_main(["eval", "--est", est, "--gt", gt, "--profile", "b2-industrial", "--format", "json", "--out", str(out_p)])
            self.assertEqual(rc, 0)
            payload = json.loads(out_p.read_text(encoding="utf-8"))
            self.assertEqual(payload["status"], "PASS")
        self.assertEqual(cli_main(["loop", "--est", bad, "--profile", "go2-edu"]), 1)

    def test_cli_demo_command(self) -> None:
        self.assertEqual(cli_main(["demo", "--profile", "b2-industrial"]), 0)


if __name__ == "__main__":
    unittest.main()
