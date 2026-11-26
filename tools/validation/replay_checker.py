#!/usr/bin/env python3
"""Training-free replay checker for localization /pose vs ground-truth CSVs.

Accepts CSV files with columns:
  - position: x, y (optional timestamp: t / time / timestamp / stamp)
  - heading: yaw / theta (radians) OR quaternion (qx, qy, qz, qw / orientation_x..w)

Computes and prints:
  - Position error (RMSE, mean, max, final endpoint error in metres)
  - Heading error (wrapped [-pi, pi] RMSE, mean, max in degrees & radians)
  - Path-length error (L_pose, L_gt, absolute error in metres, relative % error)
"""

import argparse
import csv
import json
import math
from pathlib import Path
from typing import Dict, List, Optional, Tuple


def _wrap_angle(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


def _quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    siny = 2.0 * (qw * qz + qx * qy)
    cosy = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny, cosy)


def _pick_col(fieldnames: List[str], candidates: Tuple[str, ...]) -> Optional[str]:
    lower_map = {c.lower(): c for c in fieldnames}
    for cand in candidates:
        if cand in lower_map:
            return lower_map[cand]
    return None


def load_trajectory_csv(path: Path) -> List[Tuple[float, float, float, float]]:
    """Return list of (t, x, y, yaw_rad) tuples from a pose or ground-truth CSV."""
    with path.open("r", encoding="utf-8", newline="") as fh:
        reader = csv.DictReader(fh)
        if not reader.fieldnames:
            raise ValueError(f"Empty or headerless CSV: {path}")

        t_col = _pick_col(reader.fieldnames, ("t", "time", "timestamp", "stamp", "time_s"))
        x_col = _pick_col(reader.fieldnames, ("x", "pos_x", "position_x"))
        y_col = _pick_col(reader.fieldnames, ("y", "pos_y", "position_y"))
        yaw_col = _pick_col(reader.fieldnames, ("yaw", "theta", "heading", "yaw_rad"))
        yaw_deg_col = _pick_col(reader.fieldnames, ("yaw_deg", "heading_deg"))
        qx_col = _pick_col(reader.fieldnames, ("qx", "orientation_x"))
        qy_col = _pick_col(reader.fieldnames, ("qy", "orientation_y"))
        qz_col = _pick_col(reader.fieldnames, ("qz", "orientation_z"))
        qw_col = _pick_col(reader.fieldnames, ("qw", "orientation_w"))

        if not (x_col and y_col):
            raise ValueError(f"{path}: missing x/y columns in {reader.fieldnames}")

        traj: List[Tuple[float, float, float, float]] = []
        for idx, row in enumerate(reader):
            t_val = float(row[t_col]) if t_col else float(idx)
            x_val = float(row[x_col])
            y_val = float(row[y_col])
            if yaw_col:
                yaw_val = float(row[yaw_col])
            elif yaw_deg_col:
                yaw_val = math.radians(float(row[yaw_deg_col]))
            elif qx_col and qy_col and qz_col and qw_col:
                yaw_val = _quat_to_yaw(
                    float(row[qx_col]), float(row[qy_col]), float(row[qz_col]), float(row[qw_col])
                )
            else:
                raise ValueError(f"{path}: missing yaw or quaternion columns in {reader.fieldnames}")
            traj.append((t_val, x_val, y_val, _wrap_angle(yaw_val)))

    if len(traj) < 2:
        raise ValueError(f"{path}: need at least 2 samples to evaluate path length.")
    return traj


def _path_length(traj: List[Tuple[float, float, float, float]]) -> float:
    return sum(
        math.hypot(traj[i][1] - traj[i - 1][1], traj[i][2] - traj[i - 1][2])
        for i in range(1, len(traj))
    )


def _interp_gt(gt: List[Tuple[float, float, float, float]], t_query: float) -> Tuple[float, float, float]:
    if t_query <= gt[0][0]:
        return gt[0][1], gt[0][2], gt[0][3]
    if t_query >= gt[-1][0]:
        return gt[-1][1], gt[-1][2], gt[-1][3]
    lo, hi = 0, len(gt) - 1
    while lo + 1 < hi:
        mid = (lo + hi) // 2
        if gt[mid][0] <= t_query:
            lo = mid
        else:
            hi = mid
    t0, x0, y0, yaw0 = gt[lo]
    t1, x1, y1, yaw1 = gt[hi]
    alpha = (t_query - t0) / max(1e-9, t1 - t0)
    x = x0 + alpha * (x1 - x0)
    y = y0 + alpha * (y1 - y0)
    yaw = _wrap_angle(yaw0 + alpha * _wrap_angle(yaw1 - yaw0))
    return x, y, yaw


def evaluate_replay(
    pose_traj: List[Tuple[float, float, float, float]],
    gt_traj: List[Tuple[float, float, float, float]],
    align: str = "time",
) -> Dict[str, float]:
    pos_errs: List[float] = []
    hdg_errs: List[float] = []

    if align == "index":
        n = min(len(pose_traj), len(gt_traj))
        for i in range(n):
            _, px, py, pyaw = pose_traj[i]
            _, gx, gy, gyaw = gt_traj[i]
            pos_errs.append(math.hypot(px - gx, py - gy))
            hdg_errs.append(abs(_wrap_angle(pyaw - gyaw)))
    else:
        for t, px, py, pyaw in pose_traj:
            gx, gy, gyaw = _interp_gt(gt_traj, t)
            pos_errs.append(math.hypot(px - gx, py - gy))
            hdg_errs.append(abs(_wrap_angle(pyaw - gyaw)))

    n = len(pos_errs)
    pos_rmse = math.sqrt(sum(e * e for e in pos_errs) / n)
    pos_mean = sum(pos_errs) / n
    pos_max = max(pos_errs)
    final_pos_err = pos_errs[-1]

    hdg_rmse_rad = math.sqrt(sum(e * e for e in hdg_errs) / n)
    hdg_mean_rad = sum(hdg_errs) / n
    hdg_max_rad = max(hdg_errs)

    len_pose = _path_length(pose_traj)
    len_gt = _path_length(gt_traj)
    len_err = abs(len_pose - len_gt)
    len_rel_pct = (100.0 * len_err / len_gt) if len_gt > 1e-9 else 0.0

    return {
        "samples": float(n),
        "pos_rmse_m": pos_rmse,
        "pos_mean_m": pos_mean,
        "pos_max_m": pos_max,
        "final_pos_err_m": final_pos_err,
        "hdg_rmse_rad": hdg_rmse_rad,
        "hdg_mean_rad": hdg_mean_rad,
        "hdg_max_rad": hdg_max_rad,
        "hdg_rmse_deg": math.degrees(hdg_rmse_rad),
        "hdg_mean_deg": math.degrees(hdg_mean_rad),
        "hdg_max_deg": math.degrees(hdg_max_rad),
        "path_len_pose_m": len_pose,
        "path_len_gt_m": len_gt,
        "path_len_err_m": len_err,
        "path_len_rel_pct": len_rel_pct,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Check recorded /pose CSV against ground-truth CSV.")
    parser.add_argument("--pose-csv", required=True, type=Path, help="Recorded /pose CSV file")
    parser.add_argument("--gt-csv", required=True, type=Path, help="Ground-truth pose CSV file")
    parser.add_argument("--align", choices=("time", "index"), default="time", help="Alignment mode")
    parser.add_argument("--json-out", type=Path, default=None, help="Optional JSON metrics output path")
    args = parser.parse_args()

    pose_traj = load_trajectory_csv(args.pose_csv)
    gt_traj = load_trajectory_csv(args.gt_csv)
    metrics = evaluate_replay(pose_traj, gt_traj, align=args.align)

    print("Replay Localization Error Summary")
    print(f"  Samples Compared  : {int(metrics['samples'])}")
    print(
        f"  Position Error    : RMSE={metrics['pos_rmse_m']:.4f} m | "
        f"Mean={metrics['pos_mean_m']:.4f} m | Max={metrics['pos_max_m']:.4f} m | "
        f"Final={metrics['final_pos_err_m']:.4f} m"
    )
    print(
        f"  Heading Error     : RMSE={metrics['hdg_rmse_deg']:.2f} deg ({metrics['hdg_rmse_rad']:.4f} rad) | "
        f"Mean={metrics['hdg_mean_deg']:.2f} deg | Max={metrics['hdg_max_deg']:.2f} deg"
    )
    print(
        f"  Path-Length Error : Pose={metrics['path_len_pose_m']:.4f} m | GT={metrics['path_len_gt_m']:.4f} m | "
        f"Abs={metrics['path_len_err_m']:.4f} m ({metrics['path_len_rel_pct']:.2f}%)"
    )

    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(metrics, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
