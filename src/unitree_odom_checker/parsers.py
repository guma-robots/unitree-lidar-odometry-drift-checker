"""Zero-dependency parsers for TUM, KITTI, and CSV trajectory exports."""

from __future__ import annotations

import csv
from dataclasses import dataclass
import math
from pathlib import Path
from typing import List, Optional


@dataclass(frozen=True)
class PoseSample:
    timestamp: float
    x: float
    y: float
    z: float
    qx: float = 0.0
    qy: float = 0.0
    qz: float = 0.0
    qw: float = 1.0


def _ensure_all_finite(vals: List[float], line_no: int) -> None:
    if any(not math.isfinite(v) for v in vals):
        raise ValueError(f"Non-finite NaN/Inf pose coordinate at line {line_no} (fail-closed).")


def detect_format(path: Path, explicit_fmt: Optional[str] = None) -> str:
    if explicit_fmt:
        fmt = explicit_fmt.strip().lower()
        if fmt not in {"tum", "kitti", "csv"}:
            raise ValueError(f"Unsupported trajectory format '{explicit_fmt}'. Choose tum, kitti, or csv.")
        return fmt
    suffix = path.suffix.lower()
    if suffix == ".tum":
        return "tum"
    if suffix == ".csv":
        return "csv"
    # Peek first non-empty, non-comment line to distinguish TUM (8 cols) vs KITTI (12 cols)
    for line in path.read_text(encoding="utf-8").splitlines():
        s = line.strip()
        if not s or s.startswith("#"):
            continue
        if "," in s:
            return "csv"
        parts = s.split()
        if len(parts) == 12:
            return "kitti"
        if len(parts) == 8:
            return "tum"
    raise ValueError(f"Unable to auto-detect format for '{path.name}'. Specify --input-format tum|kitti|csv.")


def load_trajectory(path: str | Path, fmt: Optional[str] = None, kitti_hz: float = 10.0) -> List[PoseSample]:
    """Load poses from TUM, KITTI, or CSV trajectory files."""
    p = Path(path)
    chosen = detect_format(p, fmt)
    lines = p.read_text(encoding="utf-8").splitlines()
    poses: List[PoseSample] = []

    if chosen == "tum":
        for idx, raw in enumerate(lines, start=1):
            s = raw.strip()
            if not s or s.startswith("#"):
                continue
            parts = s.split()
            if len(parts) != 8:
                raise ValueError(f"TUM line {idx} must have 8 columns, got {len(parts)}.")
            vals = [float(x) for x in parts]
            _ensure_all_finite(vals, idx)
            poses.append(PoseSample(*vals))
    elif chosen == "kitti":
        if kitti_hz <= 0.0:
            raise ValueError("kitti_hz must be > 0.")
        dt = 1.0 / kitti_hz
        frame_idx = 0
        for idx, raw in enumerate(lines, start=1):
            s = raw.strip()
            if not s or s.startswith("#"):
                continue
            parts = s.split()
            if len(parts) != 12:
                raise ValueError(f"KITTI line {idx} must have 12 floats (3x4 pose matrix), got {len(parts)}.")
            vals = [float(x) for x in parts]
            _ensure_all_finite(vals, idx)
            # Standard KITTI 3x4 row-major [r00 r01 r02 tx r10 r11 r12 ty r20 r21 r22 tz]
            poses.append(PoseSample(timestamp=round(frame_idx * dt, 6), x=vals[3], y=vals[7], z=vals[11]))
            frame_idx += 1
    else:
        non_empty = [l for l in lines if l.strip() and not l.strip().startswith("#")]
        if not non_empty:
            raise ValueError(f"CSV file '{p.name}' has no trajectory rows.")
        reader = csv.DictReader(non_empty)
        if not reader.fieldnames:
            raise ValueError(f"CSV file '{p.name}' missing header row.")
        fields = {f.strip().lower(): f for f in reader.fieldnames}
        ts_key = fields.get("timestamp") or fields.get("time") or fields.get("t")
        x_key = fields.get("x") or fields.get("tx")
        y_key = fields.get("y") or fields.get("ty")
        z_key = fields.get("z") or fields.get("tz")
        if not all([ts_key, x_key, y_key, z_key]):
            raise ValueError("CSV must contain timestamp/time/t and x/y/z (or tx/ty/tz) headers.")
        for idx, row in enumerate(reader, start=2):
            vals = [float(row[ts_key]), float(row[x_key]), float(row[y_key]), float(row[z_key])]
            _ensure_all_finite(vals, idx)
            poses.append(PoseSample(timestamp=vals[0], x=vals[1], y=vals[2], z=vals[3]))

    if len(poses) < 2:
        raise ValueError(f"Trajectory '{p.name}' must have at least 2 poses (got {len(poses)}).")
    return poses
