"""Command-line interface for unitree-odom-check."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
from typing import List, Optional

from .evaluator import ODOM_PROFILES, evaluate_loop_closure, evaluate_trajectory_pair
from .parsers import PoseSample, load_trajectory


def _build_demo_pair() -> tuple[List[PoseSample], List[PoseSample]]:
    # 10m square loop at 10 Hz (0.1 s step, 1.0 m/s)
    gt = [
        PoseSample(0.0, 0.0, 0.0, 0.0),
        PoseSample(1.0, 1.0, 0.0, 0.0),
        PoseSample(2.0, 2.0, 0.0, 0.0),
        PoseSample(3.0, 2.0, 1.0, 0.0),
        PoseSample(4.0, 2.0, 2.0, 0.0),
        PoseSample(5.0, 1.0, 2.0, 0.0),
        PoseSample(6.0, 0.0, 2.0, 0.0),
        PoseSample(7.0, 0.0, 1.0, 0.0),
        PoseSample(8.0, 0.0, 0.0, 0.0),
    ]
    est = [
        PoseSample(p.timestamp, p.x + 0.01 * i, p.y - 0.005 * i, p.z)
        for i, p in enumerate(gt)
    ]
    return est, gt


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="unitree-odom-check",
        description="Zero-dependency ATE, RPE & loop-closure drift audit CLI for Unitree LiDAR odometry.",
    )
    sub = parser.add_subparsers(dest="command", required=True)
    profiles = sorted(ODOM_PROFILES.keys())

    p_eval = sub.add_parser("eval", help="Compare an estimated trajectory against ground truth.")
    p_eval.add_argument("--est", required=True, help="Estimated trajectory path (TUM / KITTI / CSV).")
    p_eval.add_argument("--gt", required=True, help="Ground-truth trajectory path (TUM / KITTI / CSV).")
    p_eval.add_argument("--profile", choices=profiles, default="go2-edu")
    p_eval.add_argument("--input-format", choices=["tum", "kitti", "csv"], default=None)
    p_eval.add_argument("--no-align-origin", action="store_true")
    p_eval.add_argument("--strict", action="store_true", help="Exit code 2 on WARN status.")
    p_eval.add_argument("--format", choices=["text", "json"], default="text")
    p_eval.add_argument("--out", help="Write report output to a file path.")

    p_loop = sub.add_parser("loop", help="Audit a single trajectory for drops, jumps & loop closure.")
    p_loop.add_argument("--est", required=True, help="Trajectory path (TUM / KITTI / CSV).")
    p_loop.add_argument("--profile", choices=profiles, default="go2-edu")
    p_loop.add_argument("--input-format", choices=["tum", "kitti", "csv"], default=None)
    p_loop.add_argument("--strict", action="store_true")
    p_loop.add_argument("--format", choices=["text", "json"], default="text")
    p_loop.add_argument("--out", help="Write report output to a file path.")

    p_demo = sub.add_parser("demo", help="Run a built-in synthetic 8-meter square loop check.")
    p_demo.add_argument("--profile", choices=profiles, default="b2-industrial")
    p_demo.add_argument("--format", choices=["text", "json"], default="text")
    p_demo.add_argument("--out", help="Write demo output to a file path.")

    return parser


def main(argv: Optional[List[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.command == "demo":
        est, gt = _build_demo_pair()
        rep = evaluate_trajectory_pair(est, gt, profile_name=args.profile)
    elif args.command == "eval":
        est = load_trajectory(args.est, fmt=args.input_format)
        gt = load_trajectory(args.gt, fmt=args.input_format)
        rep = evaluate_trajectory_pair(est, gt, profile_name=args.profile, align_origin=not args.no_align_origin)
    else:
        est = load_trajectory(args.est, fmt=args.input_format)
        rep = evaluate_loop_closure(est, profile_name=args.profile)

    rendered = json.dumps(rep.to_dict(), indent=2) if args.format == "json" else rep.to_text()
    if args.out:
        Path(args.out).write_text(rendered + "\n", encoding="utf-8")
    else:
        print(rendered)

    if rep.status == "REJECT":
        return 1
    if rep.status == "WARN" and getattr(args, "strict", False):
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
