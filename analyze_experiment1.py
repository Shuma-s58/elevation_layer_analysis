#!/usr/bin/env python3
"""Extract road grid height ranges from a stationary ROS 2 SQLite rosbag.

Requires numpy, matplotlib (the shared obstacle parser imports matplotlib).
The extracted cells use an odom-fixed 0.10 m grid and at least two points.
"""
import argparse
import csv
import tempfile
from pathlib import Path

import numpy as np

from analyze_experiment2 import CDR, extract_zip, grid_ranges, read_index, rotation


def analyze(bag, output, samples=100, grid=0.1, max_tf_gap=0.2):
    output.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='rosbag_road_') as temp:
        conns, clouds, pose_t, pose_xyz, pose_q, static, _ = read_index(
            extract_zip(bag, Path(temp)))
        sensor_xyz, sensor_q = static
        sensor_xyz = np.asarray(sensor_xyz)
        sensor_R = rotation(sensor_q)
        selected = np.unique(np.rint(np.linspace(
            0, len(clouds) - 1, min(samples, len(clouds)))).astype(int))
        rows = []
        for update_id, ci in enumerate(selected):
            _, file_index, row_id = clouds[ci]
            blob = conns[file_index].execute(
                'SELECT data FROM messages WHERE id=?', (row_id,)).fetchone()[0]
            stamp, frame, raw = CDR(blob).cloud()
            if frame != 'livox_frame':
                raise ValueError(f'Expected livox_frame, got {frame}')
            base = raw @ sensor_R.T + sensor_xyz
            dx = base[:, 0] - sensor_xyz[0]
            side = base[:, 1] - sensor_xyz[1]
            radial = np.hypot(dx, side)
            valid = np.isfinite(base).all(axis=1) & (np.linalg.norm(raw, axis=1) > .1)
            valid &= ~((base[:, 0] >= -.3) & (base[:, 0] <= .6) &
                       (np.abs(base[:, 1]) <= .3))
            valid &= (dx > 0) & (np.abs(side) <= dx)
            valid &= (radial >= .25) & (radial < 2.25)
            valid &= (base[:, 2] >= -.2) & (base[:, 2] <= .06)
            pi = int(np.searchsorted(pose_t, stamp))
            pi = min(max(pi, 1), len(pose_t) - 1)
            if abs(pose_t[pi-1] - stamp) <= abs(pose_t[pi] - stamp):
                pi -= 1
            gap = abs(pose_t[pi] - stamp)
            if gap > max_tf_gap:
                raise ValueError(f'Missing nearby odom TF: {gap:.3f}s '
                                 f'(limit {max_tf_gap}s)')
            xyz = base @ rotation(pose_q[pi]).T + pose_xyz[pi]
            for height_range, point_count, ids in grid_ranges(xyz, base, valid, grid):
                # One range per occupied odom cell per sampled cloud.
                cell = np.floor(xyz[ids[0], :2] / grid)
                center_odom = (cell + .5) * grid
                center_base = (center_odom - pose_xyz[pi, :2]) @ rotation(pose_q[pi])[:2, :2]
                distance = float(np.hypot(*(center_base - sensor_xyz[:2])))
                rows.append((update_id, distance, height_range, point_count))
        for conn in conns:
            conn.close()
    if not rows:
        raise ValueError('No valid road cells; check the point-cloud frame, '
                         'mount TF, footprint, road height limits and ROI')
    path = output / 'cells.csv'
    with path.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.writer(stream)
        writer.writerow(('update_id', 'cell_center_distance_m', 'height_range_m',
                         'point_count'))
        writer.writerows(rows)
    print(f'Road: {len(selected)} clouds, {len(rows)} valid cells -> {path}')
    return path


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bag', type=Path, required=True,
                        help='rosbag ZIP, .db3, or rosbag directory')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--samples', type=int, default=100)
    parser.add_argument('--grid', type=float, default=.1)
    args = parser.parse_args()
    if args.samples < 1 or args.grid <= 0:
        parser.error('--samples and --grid must be positive')
    analyze(args.bag, args.output, args.samples, args.grid)
