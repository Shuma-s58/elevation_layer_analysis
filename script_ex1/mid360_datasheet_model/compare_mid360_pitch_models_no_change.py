#!/usr/bin/env python3
"""Compare rosbag point counts with theoretical ray models based on the MID-360 datasheet.

Input: rosbag2 SQLite directory, .db3, or ZIP containing .db3 files
(ROS 2 Humble CDR PointCloud2 and TF). ZIP files are extracted temporarily.
Each cloud selects exactly one 10 cm odom-grid cell on the LiDAR forward axis
at every requested distance. Zero-count cells remain in the mean/median/p95.
The nominal, forward/down-pitched, and backward/up-pitched models integrate over
those same world-grid squares and average their expected counts over the same
updates. The output includes a single-panel comparison PNG and CSV files.

Example:
    python3 compare_mid360_pitch_models_no_change.py normal.zip --pitch-deg 2

It is a uniform-angular-ray approximation, not an exact MID-360 scan pattern or
manufacturer's accuracy curve.

Dependencies: numpy, matplotlib. No ROS installation required.
"""
import argparse
from collections import deque
from contextlib import contextmanager
import csv
import heapq
import shutil
import sqlite3
import struct
import tempfile
import zipfile
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


class CDR:
    def __init__(self, blob):
        if len(blob) < 4 or blob[0] != 0 or blob[1] not in (0, 1):
            raise ValueError("Expected CDR encapsulation")
        self.b, self.p, self.end = blob, 4, "<" if blob[1] == 1 else ">"

    def value(self, fmt):
        size = struct.calcsize(fmt)
        self.p = 4 + (self.p - 4 + size - 1) // size * size
        v = struct.unpack_from(self.end + fmt, self.b, self.p)
        self.p += size
        return v[0] if len(v) == 1 else v

    def string(self):
        n = self.value("I")
        result = self.b[self.p:self.p + n].rstrip(b"\0").decode()
        self.p += n
        return result

    def header(self):
        sec, ns, frame = self.value("i"), self.value("I"), self.string()
        return sec + ns * 1e-9, frame.lstrip("/")

    def tf(self):
        out = []
        for _ in range(self.value("I")):
            stamp, parent = self.header()
            child = self.string().lstrip("/")
            translation = np.array([self.value("d") for _ in range(3)])
            quat = np.array([self.value("d") for _ in range(4)])
            out.append((stamp, parent, child, translation, quat))
        return out

    def cloud_xyz(self, wanted_frame):
        stamp, frame = self.header()
        if frame != wanted_frame:
            raise ValueError(f"Cloud frame {frame!r} != requested {wanted_frame!r}")
        height, width = self.value("I"), self.value("I")
        fields = {}
        for _ in range(self.value("I")):
            name, offset, datatype, count = self.string(), self.value("I"), self.value("B"), self.value("I")
            fields[name] = (offset, datatype, count)
        big = bool(self.value("B"))
        point_step, row_step = self.value("I"), self.value("I")
        n = self.value("I")
        data = memoryview(self.b)[self.p:self.p + n]
        if len(data) != n:
            raise ValueError("Truncated PointCloud2 data")
        if row_step < point_step * width or n < row_step * height:
            raise ValueError("Invalid PointCloud2 shape")
        names, formats, offsets = [], [], []
        for axis in "xyz":
            if axis not in fields or fields[axis][1:] != (7, 1):
                raise ValueError(f"{axis} must be a scalar FLOAT32 PointField")
            names.append(axis)
            offsets.append(fields[axis][0])
            formats.append((">" if big else "<") + "f4")
        if max(offsets) + 4 > point_step:
            raise ValueError("PointField offset exceeds point_step")
        dtype = np.dtype({"names": names, "formats": formats,
                          "offsets": offsets, "itemsize": point_step})
        rows = [np.frombuffer(data[r * row_step:r * row_step + width * point_step], dtype=dtype)
                for r in range(height)]
        points = np.concatenate(rows) if rows else np.empty(0, dtype=dtype)
        return stamp, np.column_stack([points[k] for k in names])


def rotation(q):
    x, y, z, w = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def pitch_rotation(angle_deg):
    """Active rotation about base_link +Y (positive: sensor x axis tilts downward)."""
    angle = np.deg2rad(angle_deg)
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, 0.0, s],
                     [0.0, 1.0, 0.0],
                     [-s, 0.0, c]])


def bag_files(path):
    files = sorted(path.glob("*.db3")) if path.is_dir() else [path]
    if not files or any(not f.is_file() for f in files):
        raise FileNotFoundError(f"No .db3 rosbag files: {path}")
    return files


@contextmanager
def bag_input(path):
    if path.suffix.lower() != ".zip":
        yield bag_files(path)
        return
    with tempfile.TemporaryDirectory(prefix="mid360_rosbag_") as temp, zipfile.ZipFile(path) as archive:
        files = []
        names = set()
        for entry in archive.infolist():
            if entry.is_dir() or Path(entry.filename).suffix.lower() != ".db3":
                continue
            # Extract database contents only; do not use archive paths as output paths.
            name = Path(entry.filename).name
            if name in names:
                raise ValueError(f"Duplicate .db3 filename in ZIP: {name}")
            names.add(name)
            destination = Path(temp) / name
            with archive.open(entry) as source, destination.open("wb") as target:
                shutil.copyfileobj(source, target)
            files.append(destination)
        if not files:
            raise ValueError(f"No .db3 file in ZIP: {path}")
        yield sorted(files)


def connect_files(files):
    conns = []
    try:
        for f in files:
            db = sqlite3.connect(f"file:{f.resolve()}?mode=ro", uri=True)
            topics = {name: (id_, typ, serialization) for id_, name, typ, serialization in
                      db.execute("SELECT id,name,type,serialization_format FROM topics")}
            conns.append((db, topics))
        yield conns
    finally:
        for db, _ in conns:
            db.close()


def messages(conns, topic):
    streams = []
    for db, topics in conns:
        if topic not in topics:
            continue
        id_, typ, fmt = topics[topic]
        if fmt != "cdr":
            raise ValueError(f"Unsupported serialization {fmt} for {topic}")
        expected = "sensor_msgs/msg/PointCloud2" if topic != "/tf" and topic != "/tf_static" else "tf2_msgs/msg/TFMessage"
        if typ != expected:
            raise ValueError(f"Unexpected type for {topic}: {typ}")
        streams.append(iter(db.execute("SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp", (id_,))))
    return heapq.merge(*streams, key=lambda row: row[0])


def nearest_pose(t, stamps, positions, rotations, max_gap):
    ix = int(np.searchsorted(stamps, t))
    ix = min(range(max(ix-1, 0), min(ix+1, len(stamps))), key=lambda j: abs(stamps[j]-t))
    if abs(stamps[ix]-t) > max_gap:
        raise ValueError(f"No nearby odom -> base_link TF for {t:.3f} s (gap {abs(stamps[ix]-t):.3f} s)")
    return positions[ix], rotations[ix]


def tf_chain(parent, child, static_tf, dynamic_tf):
    """Find a directed TF path, including static intermediate frames."""
    adjacency = {}
    for edge in set(static_tf) | set(dynamic_tf):
        adjacency.setdefault(edge[0], []).append(edge[1])
    queue = deque([(parent, [])])
    visited = {parent}
    while queue:
        frame, path = queue.popleft()
        if frame == child:
            return path
        for next_frame in adjacency.get(frame, []):
            if next_frame not in visited:
                visited.add(next_frame)
                queue.append((next_frame, path + [(frame, next_frame)]))
    edges = ", ".join(f"{p}->{c}" for p, c in sorted(set(static_tf) | set(dynamic_tf)))
    raise ValueError(f"No TF path {parent} -> {child}. Recorded edges: {edges or '(none)'}")


def pose_on_chain(t, chain, static_tf, dynamic_tf, max_gap):
    pos, rot = np.zeros(3), np.eye(3)
    for edge in chain:
        if edge in static_tf:
            translation, orientation = static_tf[edge]
        else:
            translation, orientation = nearest_pose(t, *dynamic_tf[edge], max_gap)
        pos = pos + rot @ translation
        rot = rot @ orientation
    return pos, rot


def model_cell_count(cell, lidar_xy, heading, sensor_xyz, sensor_rot, height, a, grid_samples):
    side = a.cell_size
    uv = (np.arange(grid_samples) + .5) / grid_samples
    xx, yy = np.meshgrid((cell[0] + uv) * side, (cell[1] + uv) * side)
    dx, dy = xx - lidar_xy[0], yy - lidar_xy[1]
    forward = heading[0]*dx + heading[1]*dy
    lateral = -heading[1]*dx + heading[0]*dy
    radius = np.hypot(dx, dy)
    # Ground ray in base_link, then transform to the actual sensor frame from /tf_static.
    # In the supplied bag the sensor Z axis points down, so close ground returns
    # appear at positive sensor-frame elevation, well beyond 27 degrees.
    base_ray = np.stack((forward, lateral, np.full_like(forward, -height)), axis=-1)
    sensor_ray = base_ray @ sensor_rot
    elevation = np.arctan2(sensor_ray[..., 2], np.hypot(sensor_ray[..., 0], sensor_ray[..., 1]))
    valid = ((forward > 0) & (np.abs(lateral) <= forward) &
             (radius >= a.min_radius) & (radius < a.max_radius) &
             (elevation >= np.deg2rad(a.sensor_elev_min_deg)) &
             (elevation <= np.deg2rad(a.sensor_elev_max_deg)) &
             ~((forward + sensor_xyz[0] >= a.footprint_x_min) &
               (forward + sensor_xyz[0] <= a.footprint_x_max) &
               (np.abs(lateral + sensor_xyz[1]) <= a.footprint_y)))
    density = np.zeros_like(radius)
    # Solid angle per ground area divided by cos(sensor-frame elevation) gives
    # azimuth/elevation area. This retains the correct density after rotating FOV.
    density[valid] = (height / ((radius[valid]**2 + height**2)**1.5 *
                                np.cos(elevation[valid])))
    return (a.points_per_cloud * side**2 * density.mean() /
            (2*np.pi*np.deg2rad(a.sensor_elev_max_deg - a.sensor_elev_min_deg)))


def parse_args():
    p = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("bag", type=Path, help="rosbag2 directory, .db3, or ZIP containing .db3")
    p.add_argument("--output", type=Path, default=Path("mid360_pitch_comparison_no_change"),
                   help="Output directory (default: mid360_pitch_comparison_no_change)")
    p.add_argument("--cloud-topic", default="/livox/lidar")
    p.add_argument("--cloud-frame", default="livox_frame")
    p.add_argument("--base-frame", default="base_link")
    p.add_argument("--world-frame", default="odom")
    p.add_argument("--frames", type=int, default=100, help="Evenly spaced cloud updates")
    p.add_argument("--max-tf-gap", type=float, default=.12)
    p.add_argument("--cell-size", type=float, default=.10)
    p.add_argument("--distance-min", type=float, default=.30)
    p.add_argument("--distance-max", type=float, default=2.20)
    p.add_argument("--height", type=float, default=None, help="LiDAR height above flat ground (m); default: static TF z")
    p.add_argument("--pitch-deg", type=float, default=2.0,
                   help="Magnitude of pitch error compared with nominal TF mounting (default: 2.0)")
    p.add_argument("--sensor-elev-min-deg", type=float, default=-7., help="MID-360 sensor-frame lower elevation limit")
    p.add_argument("--sensor-elev-max-deg", type=float, default=52., help="MID-360 sensor-frame upper elevation limit")
    p.add_argument("--points-per-cloud", type=float, default=20000., help="Model rays per cloud, e.g. 200k/s at 10 Hz")
    p.add_argument("--grid-samples", type=int, default=20, help="Integration samples along each cell edge")
    p.add_argument("--z-min", type=float, default=-.12, help="Ground ROI in base_link coordinates")
    p.add_argument("--z-max", type=float, default=.08)
    p.add_argument("--min-radius", type=float, default=.25)
    p.add_argument("--max-radius", type=float, default=2.25)
    p.add_argument("--footprint-x-min", type=float, default=-.3)
    p.add_argument("--footprint-x-max", type=float, default=.6)
    p.add_argument("--footprint-y", type=float, default=.3)
    return p.parse_args()


def main():
    a = parse_args()
    if not (a.frames > 0 and a.grid_samples > 0 and a.cell_size > 0 and
            a.points_per_cloud > 0 and -90 < a.sensor_elev_min_deg < a.sensor_elev_max_deg < 90 and
            a.distance_min > 0 and
            a.distance_max >= a.distance_min and a.max_tf_gap > 0 and
            a.pitch_deg >= 0):
        raise ValueError("Invalid sampling, model, distance or TF parameter")
    distances = np.arange(round(a.distance_min/a.cell_size),
                          round(a.distance_max/a.cell_size) + 1) * a.cell_size
    if not np.allclose(np.diff(distances), a.cell_size):
        raise ValueError("Invalid distance grid")
    a.output.mkdir(parents=True, exist_ok=True)
    with bag_input(a.bag) as files, contextmanager(connect_files)(files) as conns:
        static_tf = {(parent, child): (trans, rotation(q))
                     for _, blob in messages(conns, "/tf_static")
                     for _, parent, child, trans, q in CDR(blob).tf()}
        sensor_chain = tf_chain(a.base_frame, a.cloud_frame, static_tf, {})
        sensor_xyz, sensor_rot = pose_on_chain(0, sensor_chain, static_tf, {}, a.max_tf_gap)
        sensor_rot_down = pitch_rotation(a.pitch_deg) @ sensor_rot
        sensor_rot_up = pitch_rotation(-a.pitch_deg) @ sensor_rot
        height = sensor_xyz[2] if a.height is None else a.height
        if height <= 0:
            raise ValueError("Sensor height must be positive; pass --height")
        print("LiDAR static TF position in base_link (m):", sensor_xyz,
              "; sensor Z axis in base_link:", sensor_rot[:, 2])
        raw_tf = {}
        for _, blob in messages(conns, "/tf"):
            for t, parent, child, pos, q in CDR(blob).tf():
                raw_tf.setdefault((parent, child), []).append((t, pos, rotation(q)))
        dynamic_tf = {}
        for edge, samples in raw_tf.items():
            samples.sort(key=lambda sample: sample[0])
            dynamic_tf[edge] = (np.array([s[0] for s in samples]),
                                [s[1] for s in samples], [s[2] for s in samples])
        world_chain = tf_chain(a.world_frame, a.base_frame, static_tf, dynamic_tf)
        print("Using TF path:", " -> ".join([a.world_frame] + [edge[1] for edge in world_chain]))
        n_clouds = sum(db.execute("SELECT count(*) FROM messages WHERE topic_id=?", (topics[a.cloud_topic][0],)).fetchone()[0]
                       for db, topics in conns if a.cloud_topic in topics)
        if not n_clouds:
            raise ValueError(f"Missing cloud topic {a.cloud_topic}")
        selected = set(np.rint(np.linspace(0, n_clouds-1, min(a.frames, n_clouds))).astype(int))
        records = []
        for update, (bag_stamp, blob) in enumerate(messages(conns, a.cloud_topic)):
            if update not in selected:
                continue
            cloud_stamp, xyz = CDR(blob).cloud_xyz(a.cloud_frame)
            # Cloud header stamp is the reference time, consistent with the original analysis.
            pos, rot = pose_on_chain(cloud_stamp, world_chain, static_tf, dynamic_tf, a.max_tf_gap)
            base = xyz @ sensor_rot.T + sensor_xyz
            delta = base[:, :2] - sensor_xyz[:2]
            radius = np.linalg.norm(delta, axis=1)
            mask = (np.isfinite(base).all(axis=1) & (np.linalg.norm(xyz, axis=1) > .1) &
                    (delta[:, 0] > 0) & (np.abs(delta[:, 1]) <= delta[:, 0]) &
                    (radius >= a.min_radius) & (radius < a.max_radius) &
                    (base[:, 2] >= a.z_min) & (base[:, 2] <= a.z_max) &
                    ~((base[:, 0] >= a.footprint_x_min) & (base[:, 0] <= a.footprint_x_max) &
                      (np.abs(base[:, 1]) <= a.footprint_y)))
            world = base[mask] @ rot.T + pos
            cells = np.floor(world[:, :2] / a.cell_size).astype(np.int64)
            unique, counts = np.unique(cells, axis=0, return_counts=True)
            count_map = dict(zip(map(tuple, unique), counts))
            lidar_world = sensor_xyz @ rot.T + pos
            heading = rot[:2, 0].copy()
            heading /= np.linalg.norm(heading)
            for d in distances:
                # Choose the same world-grid cell in both streams, before counting points.
                target = lidar_world[:2] + d * heading
                cell = tuple(np.floor(target / a.cell_size).astype(int))
                observed = int(count_map.get(cell, 0))
                predicted_nominal = model_cell_count(
                    cell, lidar_world[:2], heading, sensor_xyz, sensor_rot,
                    height, a, a.grid_samples)
                predicted_down = model_cell_count(
                    cell, lidar_world[:2], heading, sensor_xyz, sensor_rot_down,
                    height, a, a.grid_samples)
                predicted_up = model_cell_count(
                    cell, lidar_world[:2], heading, sensor_xyz, sensor_rot_up,
                    height, a, a.grid_samples)
                records.append((update, cloud_stamp, float(d), cell[0], cell[1], observed,
                                predicted_nominal, predicted_down, predicted_up))

    with (a.output / "cell_counts.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["cloud_index", "stamp_s", "forward_target_distance_m",
                         "odom_cell_x", "odom_cell_y", "observed_points",
                         "model_nominal_points", "model_forward_down_points",
                         "model_backward_up_points"])
        writer.writerows(records)
    summary = []
    for d in distances:
        selected_rows = [r for r in records if abs(r[2]-d) < 1e-8]
        observed = np.array([r[5] for r in selected_rows])
        nominal = np.array([r[6] for r in selected_rows])
        down = np.array([r[7] for r in selected_rows])
        up = np.array([r[8] for r in selected_rows])
        summary.append((d, len(observed), observed.mean(), np.median(observed),
                        np.percentile(observed, 95), nominal.mean(), down.mean(), up.mean(),
                        np.mean(observed > 0)))
    with (a.output / "summary.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["target_distance_m", "updates_including_zero", "observed_mean",
                         "observed_median", "observed_p95", "model_nominal_mean",
                         "model_forward_down_mean", "model_backward_up_mean",
                         "observed_nonempty_fraction"])
        writer.writerows(summary)
    v = np.array(summary)
    pitch_label = f"{a.pitch_deg:g} deg"
    fig, ax = plt.subplots(figsize=(11, 7))
    ax.scatter(v[:, 0], v[:, 2], s=46, marker="o", alpha=.85,
               label="Rosbag mean (zero included)", color="#087e8b", zorder=4)
    ax.plot(v[:, 0], v[:, 5], "--", linewidth=2.2,
            label="Nominal model (TF mounting)", color="#6b6b6b", zorder=2)
    ax.plot(v[:, 0], v[:, 6], linewidth=2.7,
            label=f"Model: {pitch_label} forward/down", color="#b7462c", zorder=3)
    ax.plot(v[:, 0], v[:, 7], linewidth=2.2,
            label=f"Model: {pitch_label} backward/up", color="#d9952f", zorder=3)
    ax.scatter(v[:, 0], v[:, 3], s=38, marker="D", alpha=.55,
               label="Rosbag median", color="#4ea6ab", zorder=3)
    ax.scatter(v[:, 0], v[:, 4], s=42, marker="s", alpha=.55,
               label="Rosbag 95th percentile", color="#76609f", zorder=3)
    ax.set(xlabel="Forward target distance from LiDAR (m)",
           ylabel="Points per 10 cm cell / cloud",
           title=f"Effect of a +/-{pitch_label} MID-360 mounting-pitch error")
    ax.grid(alpha=.25)
    ax.legend(ncol=2, fontsize=9.5)
    fig.savefig(a.output / "pitch_comparison.png", dpi=200, bbox_inches="tight")
    plt.close(fig)
    print(f"Processed {len(selected)} of {n_clouds} clouds; LiDAR height: {height:.3f} m")
    print(f"Saved {a.output / 'pitch_comparison.png'}, summary.csv, cell_counts.csv")


if __name__ == "__main__":
    main()
