# Copyright 2026 zz990099
# SPDX-License-Identifier: Apache-2.0

"""Repeat isolated Nav2/Gazebo cases, record CSV/JSON and render one PNG per round."""

import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import sys

from run_gazebo import run_case
from trajectory_scenarios import BENCHMARK_CASES


def verify_round(directory, cases):
    summary = json.loads((directory / 'summary.json').read_text())
    results = summary['results']
    if (
        summary['cases'] != list(cases)
        or summary['passed'] != len(cases)
        or summary['tracking_passed'] != len(cases)
        or [item['scenario'] for item in results] != list(cases)
        or any(
            item['status'] != 'passed' or item['tracking_passed'] is not True
            or item.get('recording_version') != 2
            or item['quality_failures'] != [] or not item.get('coverage')
            for item in results
        )
    ):
        raise RuntimeError(f'incomplete or failed benchmark: {directory}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--chassis-root', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--min-path-length', type=float, default=0.0)
    parser.add_argument('--max-speed', type=float)
    parser.add_argument('--path-frame', choices=('map', 'odom'), default='map')
    parser.add_argument('--rounds', type=int, default=1)
    parser.add_argument('--start-round', type=int, default=1)
    parser.add_argument('--seed-base', type=int, default=42)
    parser.add_argument('--domain-base', type=int, help='First ROS domain, one per case')
    parser.add_argument('--commit', default=os.environ.get('GITHUB_SHA'))
    parser.add_argument('--cases', nargs='+', choices=BENCHMARK_CASES, default=BENCHMARK_CASES)
    args = parser.parse_args()
    if args.rounds < 1 or args.start_round < 1 or args.seed_base < 0:
        parser.error('rounds/start-round must be positive and seed-base nonnegative')
    if not math.isfinite(args.min_path_length) or not 0 <= args.min_path_length <= 20:
        parser.error('min-path-length must be finite and in [0, 20] metres')
    if args.max_speed is not None and (
        not math.isfinite(args.max_speed) or not 0 < args.max_speed <= 1
    ):
        parser.error('max-speed must be finite and in (0, 1] m/s')
    if args.domain_base is not None and not (
        0 <= args.domain_base <= 102 - len(args.cases) * args.rounds
    ):
        parser.error('all requested domains must fit within 0..101')
    if len(set(args.cases)) != len(args.cases):
        parser.error('duplicate cases would overwrite recordings')
    from plot_trajectories import plot_round

    repo = Path(__file__).resolve().parents[2]
    commit = (
        args.commit
        or subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=repo, text=True).strip()
    )
    failures = []
    for number in range(args.start_round, args.start_round + args.rounds):
        directory = args.output / f'round_{number:02d}'
        # Never overwrite an earlier experiment or combine samples from different runs.
        directory.mkdir(parents=True, exist_ok=False)
        seed = args.seed_base + number - 1
        (directory / 'round.json').write_text(
            json.dumps(
                {
                    'round': number,
                    'seed': seed,
                    'commit': commit,
                    'path_frame': args.path_frame,
                    'local_costmap_frame': 'odom',
                    'localization_source': 'ideal Gazebo truth map->odom'
                    if args.path_frame == 'map'
                    else 'none',
                    'odometry_source': 'raw wheel odometry',
                    'minimum_path_length_m': args.min_path_length,
                    'max_speed_m_s': args.max_speed,
                    'cases': list(args.cases),
                },
                indent=2,
            )
            + '\n'
        )
        for index, name in enumerate(args.cases):
            domain = None
            if args.domain_base is not None:
                offset = (number - args.start_round) * len(args.cases)
                domain = args.domain_base + offset + index
            print(f'ROUND {number} SEED {seed} CASE {name}', flush=True)
            try:
                run_case(
                    args.chassis_root.resolve(),
                    directory / name,
                    name,
                    domain_id=domain,
                    seed=seed,
                    record=True,
                    minimum_length=args.min_path_length,
                    max_speed=args.max_speed,
                    path_frame=args.path_frame,
                )
            except (RuntimeError, TimeoutError) as error:
                failures.append((number, name, str(error)))
                print(f'FAIL {number}/{name}: {error}', flush=True)
        # Cancellation exits immediately after cleanup. Ordinary case failures
        # still get a montage and retain the original benchmark failure.
        try:
            print(f'PNG {plot_round(directory)}', flush=True)
            verify_round(directory, args.cases)
        except Exception as error:
            if not failures:
                raise
            print(f'Round report failed: {error}', file=sys.stderr, flush=True)
    if failures:
        raise RuntimeError(f'Trajectory benchmark failures: {failures}')


if __name__ == '__main__':
    main()
