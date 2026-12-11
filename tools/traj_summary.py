"""Summarize VINS-Mono CSV trajectories (no ground truth): poses, duration, path length, extent."""
import sys
import numpy as np

for path in sys.argv[1:]:
    try:
        a = np.loadtxt(path, delimiter=",", usecols=range(8), ndmin=2)
    except (OSError, ValueError):
        print(f"{path.split('/')[-1]}: missing or empty")
        continue
    if len(a) == 0:
        print(f"{path.split('/')[-1]}: empty")
        continue
    t, p = a[:, 0] * 1e-9, a[:, 1:4]
    seg = np.linalg.norm(np.diff(p, axis=0), axis=1)
    print(f"{path.split('/')[-1]}: {len(a)} poses over {t[-1]-t[0]:.1f}s, "
          f"path {seg.sum():.2f} m, start->end {np.linalg.norm(p[-1]-p[0]):.2f} m, "
          f"extent xyz {np.round(np.ptp(p, axis=0), 2)} m, max step {seg.max() if len(seg) else 0:.3f} m")
