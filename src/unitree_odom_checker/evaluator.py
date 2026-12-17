"""ATE, RPE, frame-drop, teleport-spike, and loop-closure drift checks."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
import math
from statistics import median
from typing import Any, Dict, List, Optional, Tuple

from .parsers import PoseSample


@dataclass(frozen=True)
class OdomProfile:
    name: str
    max_speed_mps: float
    warn_ate_rmse_m: float
    reject_ate_rmse_m: float
    warn_rpe_trans_m: float
    reject_rpe_trans_m: float
    warn_loop_drift_pct: float
    reject_loop_drift_pct: float


ODOM_PROFILES: Dict[str, OdomProfile] = {
    "go2-edu": OdomProfile(
        name="go2-edu",
        max_speed_mps=6.0,
        warn_ate_rmse_m=0.15,
        reject_ate_rmse_m=0.50,
        warn_rpe_trans_m=0.05,
        reject_rpe_trans_m=0.20,
        warn_loop_drift_pct=1.0,
        reject_loop_drift_pct=3.0,
    ),
    "b2-industrial": OdomProfile(
        name="b2-industrial",
        max_speed_mps=8.0,
        warn_ate_rmse_m=0.12,
        reject_ate_rmse_m=0.40,
        warn_rpe_trans_m=0.05,
        reject_rpe_trans_m=0.18,
        warn_loop_drift_pct=0.8,
        reject_loop_drift_pct=2.5,
    ),
    "g1-edu": OdomProfile(
        name="g1-edu",
        max_speed_mps=4.0,
        warn_ate_rmse_m=0.12,
        reject_ate_rmse_m=0.40,
        warn_rpe_trans_m=0.04,
        reject_rpe_trans_m=0.15,
        warn_loop_drift_pct=0.8,
        reject_loop_drift_pct=2.5,
    ),
}


def get_odom_profile(name: str) -> OdomProfile:
    key = name.strip().lower()
    if key not in ODOM_PROFILES:
        valid = ", ".join(sorted(ODOM_PROFILES.keys()))
        raise ValueError(f"Unknown robot profile '{name}'. Choose from: {valid}")
    return ODOM_PROFILES[key]


@dataclass
class OdometryReport:
    mode: str  # pair_eval | loop_only
    robot_profile: str
    pose_count: int
    matched_count: int
    path_length_m: float
    duration_s: float
    dropped_frames: int
    non_monotonic_timestamps: int
    teleport_spikes: int
    ate_rmse_m: Optional[float]
    ate_mean_m: Optional[float]
    ate_max_m: Optional[float]
    rpe_rmse_m: Optional[float]
    loop_closure_error_m: float
    loop_drift_pct: float
    status: str  # PASS | WARN | REJECT
    warnings: List[str] = field(default_factory=list)
    reject_reasons: List[str] = field(default_factory=list)

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)

    def to_text(self) -> str:
        lines = [
            f"Unitree LiDAR Odometry Drift Report [{self.status}]",
            f"  Mode / Profile   : {self.mode} | {self.robot_profile} | poses={self.pose_count} (matched={self.matched_count})",
            f"  Path / Duration  : {self.path_length_m:.2f} m over {self.duration_s:.2f} s",
            f"  Health Counters  : dropped={self.dropped_frames}, non_monotonic={self.non_monotonic_timestamps}, teleport_spikes={self.teleport_spikes}",
            f"  Loop Closure     : end-to-start={self.loop_closure_error_m:.4f} m ({self.loop_drift_pct:.2f}% of path)",
        ]
        if self.ate_rmse_m is not None and self.rpe_rmse_m is not None:
            lines.append(
                f"  ATE / RPE        : ATE RMSE={self.ate_rmse_m:.4f} m (max={self.ate_max_m:.4f} m) | RPE RMSE={self.rpe_rmse_m:.4f} m"
            )
        for w in self.warnings:
            lines.append(f"  [WARN]   {w}")
        for r in self.reject_reasons:
            lines.append(f"  [REJECT] {r}")
        return "\n".join(lines)


def _dist3(a: PoseSample, b: PoseSample) -> float:
    return math.sqrt((a.x - b.x) ** 2 + (a.y - b.y) ** 2 + (a.z - b.z) ** 2)


def _audit_single_stream(poses: List[PoseSample], prof: OdomProfile) -> Tuple[float, float, int, int, int, float, float]:
    dts: List[float] = []
    non_monotonic = 0
    path_length = 0.0
    for i in range(1, len(poses)):
        dt = poses[i].timestamp - poses[i - 1].timestamp
        if dt <= 0.0:
            non_monotonic += 1
        else:
            dts.append(dt)
        path_length += _dist3(poses[i - 1], poses[i])

    nom_dt = median(dts) if dts else 0.1
    dropped = sum(1 for dt in dts if nom_dt > 0.0 and dt > 1.5 * nom_dt)

    teleports = 0
    for i in range(1, len(poses)):
        dt = poses[i].timestamp - poses[i - 1].timestamp
        if dt > 0.0:
            speed = _dist3(poses[i - 1], poses[i]) / dt
            if speed > prof.max_speed_mps:
                teleports += 1

    duration = max(0.0, poses[-1].timestamp - poses[0].timestamp)
    loop_err = _dist3(poses[0], poses[-1])
    loop_pct = (loop_err / path_length * 100.0) if path_length > 1e-6 else 0.0
    return path_length, duration, dropped, non_monotonic, teleports, loop_err, loop_pct


def _associate_by_timestamp(
    est: List[PoseSample],
    gt: List[PoseSample],
    max_diff_s: float = 0.05,
) -> List[Tuple[PoseSample, PoseSample]]:
    gt_sorted = sorted(gt, key=lambda p: p.timestamp)
    pairs: List[Tuple[PoseSample, PoseSample]] = []
    j = 0
    for e in sorted(est, key=lambda p: p.timestamp):
        while j + 1 < len(gt_sorted) and abs(gt_sorted[j + 1].timestamp - e.timestamp) <= abs(gt_sorted[j].timestamp - e.timestamp):
            j += 1
        if abs(gt_sorted[j].timestamp - e.timestamp) <= max_diff_s:
            pairs.append((e, gt_sorted[j]))
    return pairs


def evaluate_loop_closure(poses: List[PoseSample], profile_name: str = "go2-edu") -> OdometryReport:
    """Audit a single trajectory for drops, teleport spikes, and loop-closure drift."""
    prof = get_odom_profile(profile_name)
    path_len, dur, dropped, non_mono, teleports, loop_err, loop_pct = _audit_single_stream(poses, prof)

    warnings: List[str] = []
    rejects: List[str] = []

    if non_mono > 0:
        rejects.append(f"Found {non_mono} non-monotonic pose timestamp(s).")
    if teleports > 0:
        rejects.append(f"Detected {teleports} impossible pose jump(s) exceeding {prof.max_speed_mps:.1f} m/s.")
    if dropped > 0:
        ratio = dropped / max(1, len(poses) - 1)
        msg = f"Detected {dropped} frame gap(s) (>1.5x median dt)."
        if ratio > 0.15:
            rejects.append(msg)
        else:
            warnings.append(msg)

    if path_len > 1.0:
        if loop_pct > prof.reject_loop_drift_pct:
            rejects.append(f"Loop-closure drift {loop_pct:.2f}% ({loop_err:.3f} m) > {prof.reject_loop_drift_pct:.1f}% limit.")
        elif loop_pct > prof.warn_loop_drift_pct:
            warnings.append(f"Loop-closure drift {loop_pct:.2f}% ({loop_err:.3f} m) > {prof.warn_loop_drift_pct:.1f}% target.")

    status = "REJECT" if rejects else ("WARN" if warnings else "PASS")
    return OdometryReport(
        mode="loop_only",
        robot_profile=prof.name,
        pose_count=len(poses),
        matched_count=len(poses),
        path_length_m=round(path_len, 3),
        duration_s=round(dur, 3),
        dropped_frames=dropped,
        non_monotonic_timestamps=non_mono,
        teleport_spikes=teleports,
        ate_rmse_m=None,
        ate_mean_m=None,
        ate_max_m=None,
        rpe_rmse_m=None,
        loop_closure_error_m=round(loop_err, 4),
        loop_drift_pct=round(loop_pct, 3),
        status=status,
        warnings=warnings,
        reject_reasons=rejects,
    )


def evaluate_trajectory_pair(
    est: List[PoseSample],
    gt: List[PoseSample],
    profile_name: str = "go2-edu",
    align_origin: bool = True,
    max_diff_s: float = 0.05,
) -> OdometryReport:
    """Compare estimated trajectory against ground truth for ATE, RPE, and health."""
    prof = get_odom_profile(profile_name)
    path_len, dur, dropped, non_mono, teleports, loop_err, loop_pct = _audit_single_stream(est, prof)
    pairs = _associate_by_timestamp(est, gt, max_diff_s=max_diff_s)

    warnings: List[str] = []
    rejects: List[str] = []

    if non_mono > 0:
        rejects.append(f"Found {non_mono} non-monotonic pose timestamp(s).")
    if teleports > 0:
        rejects.append(f"Detected {teleports} impossible pose jump(s) exceeding {prof.max_speed_mps:.1f} m/s.")
    if dropped > 0:
        warnings.append(f"Detected {dropped} frame gap(s) (>1.5x median dt).")

    if len(pairs) < 2:
        rejects.append(f"Insufficient timestamp-matched poses ({len(pairs)} < 2 within {max_diff_s:.3f}s).")
        return OdometryReport(
            mode="pair_eval",
            robot_profile=prof.name,
            pose_count=len(est),
            matched_count=len(pairs),
            path_length_m=round(path_len, 3),
            duration_s=round(dur, 3),
            dropped_frames=dropped,
            non_monotonic_timestamps=non_mono,
            teleport_spikes=teleports,
            ate_rmse_m=None,
            ate_mean_m=None,
            ate_max_m=None,
            rpe_rmse_m=None,
            loop_closure_error_m=round(loop_err, 4),
            loop_drift_pct=round(loop_pct, 3),
            status="REJECT",
            warnings=warnings,
            reject_reasons=rejects,
        )

    ox, oy, oz = (
        (pairs[0][1].x - pairs[0][0].x, pairs[0][1].y - pairs[0][0].y, pairs[0][1].z - pairs[0][0].z)
        if align_origin
        else (0.0, 0.0, 0.0)
    )
    ate_errs = [
        math.sqrt((e.x + ox - g.x) ** 2 + (e.y + oy - g.y) ** 2 + (e.z + oz - g.z) ** 2)
        for e, g in pairs
    ]
    ate_rmse = math.sqrt(sum(v * v for v in ate_errs) / len(ate_errs))
    ate_mean = sum(ate_errs) / len(ate_errs)
    ate_max = max(ate_errs)

    rpe_errs: List[float] = []
    for i in range(1, len(pairs)):
        e0, g0 = pairs[i - 1]
        e1, g1 = pairs[i]
        dx = (e1.x - e0.x) - (g1.x - g0.x)
        dy = (e1.y - e0.y) - (g1.y - g0.y)
        dz = (e1.z - e0.z) - (g1.z - g0.z)
        rpe_errs.append(math.sqrt(dx * dx + dy * dy + dz * dz))
    rpe_rmse = math.sqrt(sum(v * v for v in rpe_errs) / len(rpe_errs))

    if ate_rmse > prof.reject_ate_rmse_m:
        rejects.append(f"ATE RMSE {ate_rmse:.4f} m > {prof.reject_ate_rmse_m:.2f} m limit.")
    elif ate_rmse > prof.warn_ate_rmse_m:
        warnings.append(f"ATE RMSE {ate_rmse:.4f} m > {prof.warn_ate_rmse_m:.2f} m target.")

    if rpe_rmse > prof.reject_rpe_trans_m:
        rejects.append(f"RPE RMSE {rpe_rmse:.4f} m > {prof.reject_rpe_trans_m:.2f} m limit.")
    elif rpe_rmse > prof.warn_rpe_trans_m:
        warnings.append(f"RPE RMSE {rpe_rmse:.4f} m > {prof.warn_rpe_trans_m:.2f} m target.")

    status = "REJECT" if rejects else ("WARN" if warnings else "PASS")
    return OdometryReport(
        mode="pair_eval",
        robot_profile=prof.name,
        pose_count=len(est),
        matched_count=len(pairs),
        path_length_m=round(path_len, 3),
        duration_s=round(dur, 3),
        dropped_frames=dropped,
        non_monotonic_timestamps=non_mono,
        teleport_spikes=teleports,
        ate_rmse_m=round(ate_rmse, 4),
        ate_mean_m=round(ate_mean, 4),
        ate_max_m=round(ate_max, 4),
        rpe_rmse_m=round(rpe_rmse, 4),
        loop_closure_error_m=round(loop_err, 4),
        loop_drift_pct=round(loop_pct, 3),
        status=status,
        warnings=warnings,
        reject_reasons=rejects,
    )
