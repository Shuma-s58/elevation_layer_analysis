#!/usr/bin/env python3
"""Create the road / 50 mm / 100 mm comparison boxplot from three rosbags.

Accepts ZIP archives of rosbag2 SQLite files, .db3 files, or bag directories.
The obstacle recordings must each have six paused measurement sections,
ordered 0.1, 0.3, 0.5, 1.0, 1.5, 2.0 m. Use --manifest to label sections
explicitly when pauses do not produce detectable timestamp gaps.
"""
import argparse
import shutil
import subprocess
import tempfile
import sys
from pathlib import Path


def run(command):
    subprocess.run([str(item) for item in command], check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    parser.add_argument('--road', '--zip1', type=Path, required=True,
                        help='Stationary, flat-road rosbag')
    parser.add_argument('--obstacle50', '--zip50', type=Path, required=True,
                        help='50 mm obstacle rosbag')
    parser.add_argument('--obstacle100', '--zip100', type=Path, required=True,
                        help='100 mm obstacle rosbag')
    parser.add_argument('--output', type=Path, default=Path('comparison_results'))
    parser.add_argument('--pause-gap', type=float, default=5.,
                        help='Minimum seconds between obstacle recording sections')
    parser.add_argument('--manifest', type=Path,
                        help='Optional CSV: height_mm,distance_mm,start_s,end_s')
    parser.add_argument('--samples', type=int, default=100,
                        help='Evenly spaced clouds used per road bag / obstacle section')
    # Older commands explicitly requested the now-standard fit plots.
    parser.add_argument('--also-saturating', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args()
    for path in (args.road, args.obstacle50, args.obstacle100):
        if not path.exists():
            parser.error(f'rosbag not found: {path}')
    if args.manifest and not args.manifest.is_file():
        parser.error(f'manifest not found: {args.manifest}')
    if args.samples < 1 or args.pause_gap <= 0:
        parser.error('--samples and --pause-gap must be positive')

    here = Path(__file__).resolve().parent
    output = args.output.resolve()
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        road_dir = work / 'road'
        obstacle_dir = work / 'obstacles'
        run([sys.executable, here / 'analyze_experiment1.py',
             '--bag', args.road.resolve(), '--output', road_dir,
             '--samples', args.samples])
        command = [sys.executable, here / 'analyze_experiment2.py',
                   '--zip50', args.obstacle50.resolve(),
                   '--zip100', args.obstacle100.resolve(),
                   '--output', obstacle_dir, '--pause-gap', args.pause_gap,
                   '--samples', args.samples]
        if args.manifest:
            command.extend(['--manifest', args.manifest.resolve()])
        run(command)
        run([sys.executable, here / 'plot_experiment1.py',
             '--cells', road_dir / 'cells.csv',
             '--experiment2-cells', obstacle_dir / 'cells.csv',
             '--align-experiment2', '--also-saturating', '--output', work])

        output.mkdir(parents=True, exist_ok=True)
        for name in ('experiment1_experiment2_comparison.png',
                     'experiment1_height_saturating.png',
                     'experiment1_points_saturating.png'):
            shutil.copyfile(work / name, output / name)
            print(output / name)


if __name__ == '__main__':
    main()
