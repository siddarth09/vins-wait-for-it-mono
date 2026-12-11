"""Split one continuous VINS-Mono CSV into per-bag pieces using each ROS 2 bag's time range.

usage: split_by_bag.py <vins_result.csv> <ros2_bag_dir> [<ros2_bag_dir> ...]
Writes <csv_dir>/<bag_name>_<csv_name> for each bag and prints per-bag stats.
"""
import sys
from pathlib import Path
import numpy as np
import yaml

csv = Path(sys.argv[1])
try:
    lines = [l for l in csv.read_text().splitlines() if l.strip()]
except OSError:
    sys.exit(f"{csv.name}: missing")
if not lines:
    sys.exit(f"{csv.name}: empty")
t = np.array([float(l.split(",")[0]) for l in lines])          # ns
p = np.array([[float(x) for x in l.split(",")[1:4]] for l in lines])

for bag in sys.argv[2:]:
    info = yaml.safe_load((Path(bag) / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    t0 = info["starting_time"]["nanoseconds_since_epoch"]
    t1 = t0 + info["duration"]["nanoseconds"]
    m = (t >= t0) & (t <= t1)
    name = Path(bag).name
    if not m.any():
        print(f"  {name}: no poses")
        continue
    (csv.parent / f"{name}_{csv.name}").write_text("\n".join(np.array(lines)[m]) + "\n")
    q = p[m]
    seg = np.linalg.norm(np.diff(q, axis=0), axis=1) if len(q) > 1 else np.zeros(1)
    dur = (t1 - t0) * 1e-9
    print(f"  {name}: {m.sum()} poses ({m.sum() / dur:.1f}/s over {dur:.1f}s), path {seg.sum():.1f} m, "
          f"start->end {np.linalg.norm(q[-1] - q[0]):.1f} m, max step {seg.max():.2f} m"
          + ("   <-- jumps > 1 m, tracking likely lost" if seg.max() > 1.0 else ""))
