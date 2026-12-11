"""Figures + metrics for the VINS-Mono report, from the merged-bag experiments in results/exp/.

usage (system python with OpenCV + matplotlib; rosbags comes from the project venv):
  python3 -I tools/report_figures.py <venv site-packages>
Writes report/figures/*.png and report/metrics.json.
"""
import json
import os
import sys
from pathlib import Path

import cv2
import matplotlib
import numpy as np
import yaml

sys.path.append(sys.argv[1])
from rosbags.highlevel import AnyReader  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

PROJ = Path(__file__).resolve().parent.parent
EXP = PROJ / "results" / "exp"
OUT = PROJ / "report" / "figures"
OUT.mkdir(parents=True, exist_ok=True)
plt.rcParams.update({"figure.dpi": 150, "font.size": 9, "axes.grid": True, "grid.alpha": 0.3})

BAG_COLORS = ["#2a6fdb", "#e08a1e", "#2a9d5c", "#c0392b"]
EXP_LABEL = {"E1_baseline": "E1 baseline (1.0x)", "E2_tuned": "E2 tuned (1.0x)", "E3_tuned_half": "E3 tuned (0.5x)"}

# ---------------- bag boundaries (the 4 original pieces of the merged recording) ----------------
# (name, start ns, duration ns) of the four original bags, read from their metadata.yaml;
# used when bags_ros2/ (the separately converted pieces) is not present.
PIECES = [('2023-03-14-12-12-59_31b', 1678810394000280932, 16981173511), ('2023-03-14-12-13-30_32', 1678810410985106075, 31810465867), ('2023-03-14-12-14-02_33', 1678810442800341781, 31864903262), ('2023-03-14-12-14-34_34', 1678810474670198769, 31859968985)]
bags = []
for d in sorted((PROJ / "bags_ros2").glob("*/")):
    info = yaml.safe_load((d / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    t0 = info["starting_time"]["nanoseconds_since_epoch"]
    bags.append({"name": d.name.split("_")[-1], "t0": t0, "t1": t0 + info["duration"]["nanoseconds"]})
if not bags:
    bags = [{"name": n.split("_")[-1], "t0": s, "t1": s + dur} for n, s, dur in PIECES]
T0 = bags[0]["t0"]
for b in bags:
    b["s0"], b["s1"] = (b["t0"] - T0) * 1e-9, (b["t1"] - T0) * 1e-9


def shade_bags(ax, label=True):
    for i, b in enumerate(bags):
        ax.axvspan(b["s0"], b["s1"], color=BAG_COLORS[i], alpha=0.07, lw=0)
        if label:
            ax.text((b["s0"] + b["s1"]) / 2, 1.0, "_" + b["name"], transform=ax.get_xaxis_transform(),
                    ha="center", va="bottom", fontsize=8, color=BAG_COLORS[i])


def bag_of(t_ns):
    idx = np.full(len(t_ns), -1)
    for i, b in enumerate(bags):
        idx[(t_ns >= b["t0"]) & (t_ns <= b["t1"])] = i
    return idx


# ---------------- sensor data: IMU heading, image texture, sample frames ----------------
merged = Path(os.environ.get("BAG", PROJ / "bags_merged" / "all_bags"))
imu_t, imu_w, frames, tex_t, tex_n = [], [], [], [], []
gftt = dict(maxCorners=500, qualityLevel=0.01, minDistance=10)
with AnyReader([merged]) as r:
    for c, ts, raw in r.messages(connections=r.connections):
        m = r.deserialize(raw, c.msgtype)
        if c.topic.startswith("/imu"):
            imu_t.append(ts)
            imu_w.append([m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z])
            continue
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
        g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.shape[2] == 3 else img[..., 0]
        k = len(tex_t)
        tex_t.append(ts)
        if k % 4 == 0:  # texture every 4th frame (5 Hz)
            c_ = cv2.goodFeaturesToTrack(g, **gftt)
            tex_n.append((ts, 0 if c_ is None else len(c_)))
        if k % 10 == 0:  # 2 Hz for the revisit check
            frames.append((ts, g))
imu_t = np.array(imu_t)
imu_w = np.array(imu_w)
imu_s = (imu_t - T0) * 1e-9
yaw = np.degrees(np.cumsum(imu_w[:, 2] * np.diff(imu_s, prepend=imu_s[0])))
metrics = {"recording_s": float((bags[-1]["t1"] - T0) * 1e-9), "images": len(tex_t), "imu_msgs": len(imu_t),
           "yaw_total_deg": float(yaw[-1]), "bags": [{"name": b["name"], "dur_s": b["s1"] - b["s0"]} for b in bags]}

# Fig: heading + rate
fig, ax = plt.subplots(2, 1, figsize=(7, 3.6), sharex=True)
ax[0].plot(imu_s, yaw, color="k", lw=1)
ax[0].set_ylabel("integrated yaw [deg]")
shade_bags(ax[0])
rate = np.convolve(np.degrees(imu_w[:, 2]), np.ones(40) / 40, mode="same")
ax[1].plot(imu_s, rate, color="#555", lw=0.8)
ax[1].set_ylabel("yaw rate [deg/s]")
ax[1].set_xlabel("time since start of recording [s]")
shade_bags(ax[1], label=False)
fig.tight_layout()
fig.savefig(OUT / "fig_heading.png")
plt.close(fig)

# Fig: image texture over time
tn = np.array(tex_n)
ts_tex = (tn[:, 0] - T0) * 1e-9
fig, ax = plt.subplots(figsize=(7, 2.4))
ax.plot(ts_tex, tn[:, 1], color="#555", lw=0.6, alpha=0.5)
ax.plot(ts_tex, np.convolve(tn[:, 1], np.ones(10) / 10, mode="same"), color="k", lw=1.2)
ax.set_ylabel("Shi-Tomasi corners / frame")
ax.set_xlabel("time since start of recording [s]")
shade_bags(ax)
fig.tight_layout()
fig.savefig(OUT / "fig_texture.png")
plt.close(fig)
metrics["corners_per_bag"] = {}
for i, b in enumerate(bags):
    sel = (ts_tex >= b["s0"]) & (ts_tex <= b["s1"])
    metrics["corners_per_bag"][b["name"]] = {"median": float(np.median(tn[sel, 1])), "p10": float(np.percentile(tn[sel, 1], 10))}

# Fig: sample frames, 2 per bag
fig, ax = plt.subplots(2, 4, figsize=(9, 3.6))
for i, b in enumerate(bags):
    cand = [f for f in frames if b["t0"] <= f[0] <= b["t1"]]
    for j, f in enumerate([cand[len(cand) // 4], cand[3 * len(cand) // 4]]):
        a = ax[j, i]
        a.imshow(f[1], cmap="gray")
        a.set_xticks([]); a.set_yticks([]); a.grid(False)
        a.set_title(f"_{b['name']}, t = {(f[0] - T0) * 1e-9:.0f} s", fontsize=8, color=BAG_COLORS[i])
fig.tight_layout()
fig.savefig(OUT / "fig_frames.png")
plt.close(fig)

# Fig: revisit (place recognition) matrix, ORB + fundamental-matrix RANSAC inliers between all 2 Hz frames
orb = cv2.ORB_create(1000)
feats = [orb.detectAndCompute(g, None) for _, g in frames]
bf = cv2.BFMatcher(cv2.NORM_HAMMING)
n = len(frames)
M = np.zeros((n, n))
for i in range(n):
    for j in range(i + 1, n):
        (ki, di), (kj, dj) = feats[i], feats[j]
        if di is None or dj is None:
            continue
        ms = [p[0] for p in bf.knnMatch(di, dj, k=2) if len(p) == 2 and p[0].distance < 0.75 * p[1].distance]
        if len(ms) < 15:
            continue
        p1 = np.float32([ki[a.queryIdx].pt for a in ms])
        p2 = np.float32([kj[a.trainIdx].pt for a in ms])
        _, mask = cv2.findFundamentalMat(p1, p2, cv2.FM_RANSAC, 2.0)
        if mask is not None:
            M[i, j] = M[j, i] = mask.sum()
fs = np.array([(f[0] - T0) * 1e-9 for f in frames])
far = np.abs(fs[:, None] - fs[None, :]) >= 20
best = np.unravel_index(np.argmax(np.where(far, M, 0)), M.shape)
near = (np.abs(fs[:, None] - fs[None, :]) > 0) & (np.abs(fs[:, None] - fs[None, :]) <= 1.0)
metrics["revisit"] = {"frames": n, "best_far_inliers": int(M[best]), "best_far_pair_s": [float(fs[best[0]]), float(fs[best[1]])],
                      "median_adjacent_inliers": float(np.median(M[near]))}
fig, ax = plt.subplots(figsize=(4.6, 4))
im = ax.imshow(np.minimum(M, 150), extent=[fs[0], fs[-1], fs[-1], fs[0]], cmap="magma")
ax.set_xlabel("frame time [s]"); ax.set_ylabel("frame time [s]"); ax.grid(False)
for b in bags[1:]:
    ax.axvline(b["s0"], color="w", lw=0.4, alpha=0.5); ax.axhline(b["s0"], color="w", lw=0.4, alpha=0.5)
fig.colorbar(im, ax=ax, label="RANSAC inliers (capped at 150)")
fig.tight_layout()
fig.savefig(OUT / "fig_revisit.png")
plt.close(fig)
i0, j0 = best
cv2.imwrite(str(OUT / "fig_revisit_bestpair.png"), np.hstack([frames[i0][1], frames[j0][1]]))


# ---------------- VINS runs ----------------
def load_csv(p):
    try:
        a = np.loadtxt(p, delimiter=",", usecols=range(8), ndmin=2)
    except (OSError, ValueError):
        return None
    return a if len(a) else None


runs = {}
for d in sorted(EXP.glob("E*_r*")):
    if d.name.endswith(".failed"):
        continue
    exp, r = d.name.rsplit("_r", 1)
    est = (d / "estimator.log").read_text(errors="ignore")
    trk = (d / "feature_tracker.log").read_text(errors="ignore")
    a = load_csv(d / "vins_result_no_loop.csv")
    lp = load_csv(d / "vins_result_loop.csv")
    run = {"inits": est.count("Initialization finish"), "reboots": est.count("system reboot"),
           "loops": est.count("detect loop"), "crash": "process has died" in est + trk,
           "discontinue": trk.count("image discontinue"), "per_bag": {}, "a": a, "loop": lp}
    if a is not None:
        t, p = a[:, 0], a[:, 1:4]
        step = np.r_[0, np.linalg.norm(np.diff(p, axis=0), axis=1)]
        run["step"] = step
        bi = bag_of(t)
        for i, b in enumerate(bags):
            sel = bi == i
            if sel.sum() < 2:
                run["per_bag"][b["name"]] = None
                continue
            s = step[sel][1:]
            run["per_bag"][b["name"]] = {"poses": int(sel.sum()), "path": float(s.sum()), "max_step": float(s.max()),
                                        "lost": bool(s.max() > 1.0)}
        run["path_total"] = float(step.sum())
        run["poses"] = len(a)
    runs.setdefault(exp, []).append(run)

exps = [e for e in EXP_LABEL if e in runs]
metrics["runs"] = {e: [{k: v for k, v in r.items() if k not in ("a", "loop", "step")} for r in runs[e]] for e in exps}

# Fig: top-down trajectories, one row per experiment
ncol = max(len(runs[e]) for e in exps)
fig, axs = plt.subplots(len(exps), ncol, figsize=(3.0 * ncol, 2.9 * len(exps)), squeeze=False)
for row, e in enumerate(exps):
    for col in range(ncol):
        ax = axs[row, col]
        if col >= len(runs[e]) or runs[e][col]["a"] is None:
            ax.axis("off"); continue
        r = runs[e][col]
        a = r["a"]; bi = bag_of(a[:, 0]); step = r["step"]
        for i in range(len(bags)):
            sel = bi == i
            ax.plot(a[sel, 1], a[sel, 2], ".", ms=1.2, color=BAG_COLORS[i], label="_" + bags[i]["name"])
        jumps = np.where(step > 1.0)[0]
        if len(jumps):
            ax.plot(a[jumps, 1], a[jumps, 2], "x", color="k", ms=4, mew=0.8, label="jump > 1 m")
        ax.plot(a[0, 1], a[0, 2], "o", color="k", ms=4, mfc="w")
        ax.set_aspect("equal", adjustable="datalim")
        ax.set_title(f"{EXP_LABEL[e]} - run {col + 1}", fontsize=8)
        ax.set_xlabel("x [m]", fontsize=7); ax.set_ylabel("y [m]", fontsize=7); ax.tick_params(labelsize=7)
axs[0, 0].legend(fontsize=6, markerscale=4, loc="best")
fig.tight_layout()
fig.savefig(OUT / "fig_trajectories.png")
plt.close(fig)

# Fig: zoom on the part every config handled - first 3 bags, best run of each experiment
fig, axs = plt.subplots(1, len(exps), figsize=(3.2 * len(exps), 3.0), squeeze=False)
for k, e in enumerate(exps):
    ax = axs[0, k]
    cand = [r for r in runs[e] if r["a"] is not None]
    score = [sum((r["per_bag"].get(b["name"]) or {"lost": True})["lost"] for b in bags[:3]) for r in cand]
    r = cand[int(np.argmin(score))]
    a = r["a"]; bi = bag_of(a[:, 0])
    for i in range(3):
        sel = bi == i
        ax.plot(a[sel, 1], a[sel, 2], "-", lw=1, color=BAG_COLORS[i], label="_" + bags[i]["name"])
    ax.plot(a[0, 1], a[0, 2], "o", color="k", ms=4, mfc="w")
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_title(f"{EXP_LABEL[e]}: bags _31b-_33", fontsize=8)
    ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")
axs[0, 0].legend(fontsize=7)
fig.tight_layout()
fig.savefig(OUT / "fig_traj_first3.png")
plt.close(fig)

# Fig: step size over time for every run
fig, axs = plt.subplots(len(exps), 1, figsize=(7, 1.9 * len(exps)), sharex=True, squeeze=False)
for row, e in enumerate(exps):
    ax = axs[row, 0]
    for k, r in enumerate(runs[e]):
        if r["a"] is None:
            continue
        ax.semilogy((r["a"][:, 0] - T0) * 1e-9, np.maximum(r["step"], 1e-4), lw=0.7, label=f"run {k + 1}")
    ax.axhline(1.0, color="k", ls="--", lw=0.8)
    ax.set_ylabel("step [m]")
    ax.set_title(EXP_LABEL[e], fontsize=8, loc="left")
    shade_bags(ax, label=(row == 0))
    ax.legend(fontsize=6, loc="upper left", ncol=3)
axs[-1, 0].set_xlabel("time since start of recording [s]")
fig.tight_layout()
fig.savefig(OUT / "fig_steps.png")
plt.close(fig)

# Fig: tracking-loss rate per bag per experiment
fig, ax = plt.subplots(figsize=(6, 2.6))
w = 0.8 / len(exps)
for k, e in enumerate(exps):
    frac = [np.mean([(r["per_bag"].get(b["name"]) or {"lost": True})["lost"] for r in runs[e]]) for b in bags]
    ax.bar(np.arange(len(bags)) + (k - (len(exps) - 1) / 2) * w, frac, w, label=EXP_LABEL[e])
ax.set_xticks(range(len(bags)), ["_" + b["name"] for b in bags])
ax.set_ylabel("runs with a jump > 1 m")
ax.set_ylim(0, 1.05)
ax.yaxis.set_major_formatter(matplotlib.ticker.PercentFormatter(1.0))
ax.legend(fontsize=7)
fig.tight_layout()
fig.savefig(OUT / "fig_loss_rate.png")
plt.close(fig)

(PROJ / "report" / "metrics.json").write_text(json.dumps(metrics, indent=1))
print(json.dumps({k: v for k, v in metrics.items() if k != "runs"}, indent=1))
for e in exps:
    for k, r in enumerate(metrics["runs"][e]):
        pb = "  ".join(f"_{n}: " + ("-" if v is None else f"{v['path']:.1f}m/{v['max_step']:.2f}{'!' if v['lost'] else ''}")
                       for n, v in r["per_bag"].items())
        print(f"{e} r{k + 1}: inits {r['inits']} reboots {r['reboots']} loops {r['loops']} crash {r['crash']} "
              f"disc {r['discontinue']} total {r.get('path_total', 0):.1f}m | {pb}")
