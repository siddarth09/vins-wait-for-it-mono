#!/usr/bin/env python3
"""Describe VINS CSV trajectories and retained logs; no ground-truth accuracy claims."""

import argparse
import csv
from decimal import Decimal, InvalidOperation
import json
import math
from pathlib import Path
import re
import sys


EVIDENCE = re.compile(
    r"Initialization finish!|init begins|excitation|not enough|misalign|"
    r"failure detection|system reboot|restart the estimator|image discontinue|"
    r"imu message in disorder|throw img|no imu between|big IMU|big translation|"
    r"big z translation|big delta_angle|error|failed|terminate|abort|segmentation|"
    r"LOOP_CLOSURE_VERIFIED|optimize pose graph",
    re.IGNORECASE,
)
VERIFIED = re.compile(
    r"\bLOOP_CLOSURE_VERIFIED\b.*\bcurrent=(\d+)\s+previous=(\d+)\s+timestamp=([0-9.]+)"
)


def read_trajectory(path, columns):
    poses = []
    errors = []
    if not path.exists():
        return poses, errors
    with path.open(newline="") as stream:
        for number, row in enumerate(csv.reader(stream), 1):
            # Both upstream writers append a trailing comma, not an extra column.
            if row and row[-1] == "":
                row.pop()
            if not row:
                continue
            try:
                if len(row) != columns:
                    raise ValueError(f"expected {columns} fields, got {len(row)}")
                stamp = Decimal(row[0])
                if not stamp.is_finite() or stamp != stamp.to_integral_value():
                    raise ValueError("timestamp must be integer nanoseconds")
                stamp_ns = int(stamp)
                # This experiment uses epoch timestamps. Reject the port's old
                # rounded-whole-seconds CSV bug rather than silently inventing precision.
                if stamp_ns < 1_000_000_000_000:
                    raise ValueError("timestamp is not epoch nanoseconds; timestamp compatibility patch required")
                values = tuple(float(value) for value in row[1:])
                if not all(math.isfinite(value) for value in values):
                    raise ValueError("non-finite pose/velocity field")
                poses.append((stamp_ns, values[:3]))
            except (ValueError, InvalidOperation) as error:
                errors.append({"line": number, "error": str(error), "row": row})
    return poses, errors


def describe(path, poses, errors):
    result = {
        "file": path.name, "exists": path.exists(), "pose_count": len(poses),
        "invalid_rows": errors, "timestamp_unit": "nanoseconds_since_epoch",
        "first_timestamp_ns": None, "last_timestamp_ns": None,
        "temporal_span_s": None, "path_length_m": None,
        "start_end_displacement_m": None, "maximum_consecutive_step": None,
        "maximum_timestamp_gap_s": None, "nonincreasing_timestamp_steps": 0,
        "coverage_note": "First-to-last output span is not proof of continuous tracking or complete input consumption.",
    }
    if not poses:
        return result
    result.update(first_timestamp_ns=poses[0][0], last_timestamp_ns=poses[-1][0],
                  minimum_timestamp_ns=min(p[0] for p in poses),
                  maximum_timestamp_ns=max(p[0] for p in poses),
                  temporal_span_s=(poses[-1][0] - poses[0][0]) / 1e9,
                  start_end_displacement_m=math.dist(poses[0][1], poses[-1][1]),
                  path_length_m=0.0)
    maximum = None
    gaps = []
    for previous, current in zip(poses, poses[1:]):
        delta_ns = current[0] - previous[0]
        gaps.append(delta_ns / 1e9)
        if delta_ns <= 0:
            result["nonincreasing_timestamp_steps"] += 1
        step = math.dist(previous[1], current[1])
        result["path_length_m"] += step
        if maximum is None or step > maximum["distance_m"]:
            maximum = {"distance_m": step, "from_timestamp_ns": previous[0],
                       "timestamp_ns": current[0], "delta_time_s": delta_ns / 1e9,
                       "seconds_since_first_pose": (current[0] - poses[0][0]) / 1e9}
    result["maximum_consecutive_step"] = maximum
    result["maximum_timestamp_gap_s"] = max(gaps) if gaps else None
    return result


def log_evidence(logs):
    evidence = []
    verified = set()
    batches = 0
    for path in sorted(logs.glob("*.log")):
        if path.name == "analysis.log":
            continue
        with path.open(errors="replace") as stream:
            for number, line in enumerate(stream, 1):
                text = line.rstrip("\n")
                if EVIDENCE.search(text):
                    evidence.append({"file": str(Path("logs") / path.name),
                                     "line": number, "text": text})
                if path.name == "pose_graph.log":
                    match = VERIFIED.search(text)
                    if match:
                        verified.add(match.groups())
                    if re.search(r"\boptimize pose graph\b", text):
                        batches += 1
    return evidence, verified, batches


def render(out, trajectories):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    figure, (xy, height) = plt.subplots(1, 2, figsize=(12, 5), constrained_layout=True)
    any_pose = False
    for name, poses, color in trajectories:
        if not poses:
            continue
        any_pose = True
        xs = [pose[1][0] for pose in poses]
        ys = [pose[1][1] for pose in poses]
        zs = [pose[1][2] for pose in poses]
        relative_time = [(pose[0] - poses[0][0]) / 1e9 for pose in poses]
        xy.plot(xs, ys, color=color, linewidth=1.1, label=name)
        xy.scatter(xs[0], ys[0], color=color, marker="o", s=35)
        xy.scatter(xs[-1], ys[-1], color=color, marker="x", s=45)
        height.plot(relative_time, zs, color=color, linewidth=1.1, label=name)
    if not any_pose:
        xy.text(0.5, 0.5, "No valid estimated poses", ha="center", va="center", transform=xy.transAxes)
        height.text(0.5, 0.5, "No valid estimated poses", ha="center", va="center", transform=height.transAxes)
    else:
        xy.legend(fontsize=8)
        height.legend(fontsize=8)
    xy.set(xlabel="World x [m]", ylabel="World y [m]", title="Estimated trajectory (circle=start, x=end)")
    xy.set_aspect("equal", adjustable="datalim")
    height.set(xlabel="Seconds since first pose of each output", ylabel="World z [m]", title="Estimated height over sensor time")
    for axis in (xy, height):
        axis.grid(True, alpha=0.3)
    figure.suptitle("VINS estimates only — no ground truth; jumps/resets may invalidate distance totals", fontsize=11)
    figure.savefig(out / "trajectory.png", dpi=160)
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", type=Path, required=True)
    args = parser.parse_args()
    out = args.run.resolve()
    run_path = out / "run.json"
    run = json.loads(run_path.read_text()) if run_path.exists() else {}
    evidence, verified, batches = log_evidence(out / "logs")
    outputs = {}
    trajectories = []
    for filename, columns, label, color in (
        ("vins_result_no_loop.csv", 11, "VIO estimate", "tab:blue"),
        ("vins_result_loop.csv", 8, "Pose-graph keyframes (not proof of loops)", "tab:orange"),
    ):
        path = out / filename
        poses, errors = read_trajectory(path, columns)
        outputs[filename] = describe(path, poses, errors)
        trajectories.append((label, poses, color))
    initialized = [entry for entry in evidence if "Initialization finish!" in entry["text"]]
    resets = [entry for entry in evidence if re.search(
        r"failure detection|system reboot|restart the estimator|image discontinue", entry["text"], re.IGNORECASE)]
    summary = {
        "run_directory": str(out), "execution_status": run.get("status"),
        "playback_state": run.get("playback_state"),
        "requested_duration_s": run.get("requested_duration_s"),
        "bag_metadata": run.get("bag_metadata"),
        "playback_wall_s": run.get("playback_wall_s"),
        "experiment_wall_s": run.get("experiment_wall_s"),
        "tracking_failure_during_playback_or_drain": run.get("tracking_failure"),
        "shutdown_anomalies": run.get("shutdown_anomalies", []),
        "tracking_observed": outputs["vins_result_no_loop.csv"]["pose_count"] > 0,
        "initialization_log_count": len(initialized),
        "reset_or_failure_evidence_line_count": len(resets),
        "outputs": outputs,
        "verified_loop_observed": True if verified or batches else None,
        "verified_loop_count": len(verified) if verified else None,
        "optimization_batches": batches if batches else None,
        "loop_evidence_note": (
            "LOOP_CLOSURE_VERIFIED is an exact accepted-connection marker when present. "
            "In this baseline with load_previous_pose_graph=0, 'optimize pose graph' proves a "
            "verified findConnection triggered optimization, but a batch can coalesce closures. "
            "Absent markers mean not measured, never zero. Nonempty loop CSVs are not loop evidence."
        ),
        "interpretation": (
            "Distances and consecutive steps describe estimates, not accuracy or error. "
            "Reinitialization, coordinate resets, jumps, and pose-graph revisions may make summed "
            "path length physically meaningless; totals include such steps without filtering. "
            "A large step alone does not establish its cause. There is no ground truth. "
            "Temporal coverage uses actual sensor-header nanoseconds from the CSV, not row count/rate."
        ),
        "evidence": evidence,
        "plot": {"file": "trajectory.png", "created": False},
    }
    (out / "evidence.json").write_text(json.dumps(evidence, indent=2) + "\n")
    result = 1 if any(item["invalid_rows"] for item in outputs.values()) else 0
    try:
        render(out, trajectories)
        summary["plot"]["created"] = True
    except ImportError as error:
        summary["plot"]["error"] = str(error)
        summary["plot"]["dependency"] = "Install python3-matplotlib in the Linux runtime."
        print(summary["plot"]["dependency"], file=sys.stderr)
        result = 1
    finally:
        (out / "summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    print(json.dumps({"summary": str(out / "summary.json"),
                      "tracking_observed": summary["tracking_observed"],
                      "verified_loop_observed": summary["verified_loop_observed"]}))
    return result


if __name__ == "__main__":
    sys.exit(main())
