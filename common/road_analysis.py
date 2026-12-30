#!/usr/bin/env python3
"""Offline road analysis for experiments 3 and 4."""
import argparse
import csv
import sys
import tempfile
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import savgol_filter

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "script_ex1"))
from analyze_experiment1 import analyze
from analyze_experiment2 import CDR, extract_zip, read_index

PHASES = ("Acceleration", "Steady", "Deceleration")
LABELS = {3: "Exp. 3 · Flat", 4: "Exp. 4 · Tile"}
COLORS = {3: "#14679e", 4: "#a64394"}


def motion(path):
    connections, clouds, _, _, _, _, _ = read_index([path])
    db = connections[0]
    try:
        types = {name: (kind, fmt) for name, kind, fmt in db.execute(
            "SELECT name,type,serialization_format FROM topics")}
        for topic, kind in [("/odom", "nav_msgs/msg/Odometry"),
                            ("/livox/lidar", "sensor_msgs/msg/PointCloud2"),
                            ("/tf_static", "tf2_msgs/msg/TFMessage")]:
            if types.get(topic) != (kind, "cdr"):
                raise ValueError(f"Unexpected or missing topic: {topic}")
        rows = []
        for data, in db.execute("SELECT data FROM messages JOIN topics ON "
                                "topics.id=topic_id WHERE name='/odom'"):
            reader = CDR(data)
            stamp, parent, child, xyz, q = reader.odom()
            if ((parent, child) != ("odom", "base_link")
                    or not np.isfinite([*xyz, *q]).all()
                    or not np.isclose(np.linalg.norm(q), 1, atol=1e-3)):
                raise ValueError(f"Invalid odometry pose at {stamp}")
            reader.p += 36 * 8  # Pose covariance, float64[36]
            twist = [reader.val("d") for _ in range(6)]
            rows.append((stamp, twist[0], twist[5]))
        times = np.array([CDR(db.execute(
            "SELECT substr(data,1,64) FROM messages WHERE id=?", (row,)
        ).fetchone()[0]).header()[0] for _, _, row in clouds])
    finally:
        db.close()
    stamps, speed, yaw = np.array(sorted(rows)).T
    if (not np.isfinite(rows).all() or np.any(np.diff(times) <= 0)
            or np.any(np.diff(stamps) <= 0)):
        raise ValueError("Check timestamps and odometry")
    nearest = np.searchsorted(stamps, times).clip(1, len(stamps)-1)
    nearest -= times - stamps[nearest-1] <= stamps[nearest] - times
    gap = abs(stamps[nearest] - times)
    if gap.max() > .2:
        raise ValueError("Missing nearby /odom")
    return times, speed[nearest], yaw[nearest], gap


def select(exp, times, speed, yaw):
    if exp == 3:
        smooth = savgol_filter(speed, 11, 3)
        accel = np.gradient(smooth, times)
        candidates = np.flatnonzero(speed >= .05)
        phase = np.select([accel > .15, accel < -.15],
                          [PHASES[0], PHASES[2]], default=PHASES[1])
        phase[speed < .05] = ""
    else:
        smooth = accel = [""] * len(times)
        phase = [""] * len(times)
        good = np.flatnonzero((speed >= .45) & (speed <= .55) & (abs(yaw) <= .10))
        candidates = max(np.split(good, np.flatnonzero(np.diff(good) > 1)+1), key=len)
    if len(candidates) < 100:
        raise ValueError(f"Exp. {exp}: only {len(candidates)} eligible frames")
    sample = candidates[np.rint(np.linspace(0, len(candidates)-1, 100)).astype(int)]
    print(f"Exp. {exp}: 100/{len(candidates)} eligible frames, "
          f"{times[candidates[0]]-times[0]:.6f}–{times[candidates[-1]]-times[0]:.6f} s, "
          f"{speed[candidates].min():.6f}–{speed[candidates].max():.6f} m/s")
    return candidates, sample, phase, smooth, accel


def process(exp, source, tables):
    with tempfile.TemporaryDirectory() as tmp:
        path, = extract_zip(source, Path(tmp))
        times, speed, yaw, gap = motion(path)
        candidates, sample, phase, smooth, accel = select(exp, times, speed, yaw)
        # With every cloud selected, update_id equals the reception-order index.
        cells = analyze(path, Path(tmp), samples=len(times))
        frame, distance, height, points = np.loadtxt(cells, delimiter=",", skiprows=1).T
    frame = frame.astype(int)
    selected = np.isin(frame, sample)
    window = (distance >= 1) & (distance < 2)
    mm = height * 1000
    for i, stamp in enumerate(times):
        d = mm[window & (frame == i)]
        tables["frames"].append(dict(experiment=exp, frame=i, stamp_s=stamp,
            elapsed_s=stamp-times[0], odom_gap_s=gap[i], speed_m_s=speed[i],
            yaw_rad_s=yaw[i], eligible=int(i in candidates), sampled=int(i in sample),
            smooth_m_s=smooth[i], accel_m_s2=accel[i], phase=phase[i], cells=len(d),
            median_mm=np.median(d) if len(d) else "",
            p95_mm=np.percentile(d, 95) if len(d) else "",
            over15=int(np.sum(d > 15))))
    for left in range(25, 225, 10):
        mask = selected & (distance >= left/100) & (distance < (left+10)/100)
        info = dict(experiment=exp, lower_m=left/100, upper_m=(left+10)/100,
                    center_m=(left+5)/100, frames=len(sample), cells=int(mask.sum()))
        median, p95 = np.percentile(mm[mask], [50, 95])
        tables["height"].append(dict(**info, median_mm=median, p95_mm=p95))
        tables["points"].append(dict(**info, median_points=np.median(points[mask])))
    d = mm[selected & window]
    for threshold in range(31):
        count = int(np.sum(d > threshold))
        tables["exceedance"].append(dict(experiment=exp, threshold_mm=threshold,
            frames=len(sample), numerator=count, denominator=len(d), rate=count/len(d)))
        if threshold == 15:
            print(f"Exp. {exp}: D > 15 mm: {count}/{len(d)} ({count/len(d):.4%})")
    if exp == 3:
        for name in PHASES:
            values = mm[window & (phase[frame] == name)]
            stats = np.percentile(values, [5, 25, 50, 75, 95])
            tables["acceleration"].append(dict(phase=name, frames=int(sum(phase == name)),
                cells=len(values), **dict(zip(("whislo","q1","med","q3","whishi"), stats))))


def plot(tables, output):
    def save(fig, name):
        for ax in fig.axes:
            ax.grid(alpha=.2)
            ax.set_axisbelow(True)
            ax.spines[["top", "right"]].set_visible(False)
        fig.savefig(output / f"{name}.png", dpi=180, bbox_inches="tight")
        plt.close(fig)

    def series(rows, key):
        return np.array([r[key] for r in rows])

    for name, metrics in [
        ("height", [("median_mm", "Median D (mm)"), ("p95_mm", "95th percentile D (mm)")]),
        ("points", [("median_points", "Median points per cell")]),
        ("exceedance", [("rate", "P(D > t)")]),
    ]:
        threshold = name == "exceedance"
        fig, axes = plt.subplots(len(metrics), figsize=(8, 6 if len(metrics)>1 else 4),
                                 sharex=True, layout="constrained", squeeze=False)
        for ax, (key, label) in zip(axes[:, 0], metrics):
            for exp in LABELS:
                rows = [r for r in tables[name] if r["experiment"] == exp]
                if not rows:
                    continue
                x = series(rows, "threshold_mm" if threshold else "center_m")
                ax.plot(x, series(rows, key), "o-" if exp == 3 else "s--",
                        color=COLORS[exp], label=LABELS[exp], ms=4, mfc="white")
            ax.set_ylabel(label)
            if threshold:
                ax.axvline(15, color=".35", ls=":", label="15 mm")
                ax.set_yscale("symlog", linthresh=.0001)
                ax.set_ylim(bottom=0)
                ax.set_title("Road cells · 1 ≤ distance < 2 m")
            ax.legend()
        ax.set_xlabel("Threshold t (mm)" if threshold else "LiDAR to cell center · band midpoint (m)")
        save(fig, name)

    if not tables["acceleration"]:
        return

    rows = [r for r in tables["frames"] if r["phase"]]
    t = series(rows, "elapsed_s")
    fig, axes = plt.subplots(3, figsize=(9, 9), layout="constrained")
    fig.suptitle("Experiment 3 · Motion and road cells at 1 ≤ distance < 2 m")
    axes[0].plot(t, series(rows, "speed_m_s"), color=".7", label="Odometry")
    axes[0].plot(t, series(rows, "smooth_m_s"), label="Smoothed")
    axes[0].set_ylabel("Speed (m/s)")
    axes[0].legend()
    axes[1].plot(t, series(rows, "accel_m_s2"), color="#bf5326")
    for boundary in (-.15, .15):
        axes[1].axhline(boundary, ls="--", color=".4")
    axes[1].set_ylabel("Acceleration (m/s²)")
    axes[1].set_xlabel("Seconds from first cloud")
    boxes = [dict(row, label=f"{row['phase']} ({row['frames']} frames)")
             for row in tables["acceleration"]]
    axes[2].bxp(boxes, showfliers=False, patch_artist=True,
                boxprops=dict(facecolor="#add5eb"), medianprops=dict(color="black"))
    axes[2].set_ylabel("Cell height range D (mm)")
    save(fig, "acceleration")


def run(experiment):
    parser = argparse.ArgumentParser(description=f"Analyze experiment {experiment}")
    parser.add_argument("--flat", type=Path)
    parser.add_argument("--tile", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    compare = (args.tile if experiment == 3 else args.flat) is not None
    folder = "ex3_ex4" if compare else f"ex{experiment}"
    output = args.output or Path("comparison_results") / folder
    tables = {key: [] for key in ("frames", "height", "points", "exceedance", "acceleration")}
    if experiment == 3 or compare:
        process(3, args.flat or Path("flat_05.zip"), tables)
    if experiment == 4 or compare:
        process(4, args.tile or Path("tail_05.zip"), tables)
    output.mkdir(parents=True, exist_ok=True)
    for key, rows in tables.items():
        if not rows:
            continue
        with (output / f"{key}.csv").open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=rows[0])
            writer.writeheader()
            writer.writerows(rows)
    plot(tables, output)
