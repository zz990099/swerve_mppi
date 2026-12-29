# Copyright 2026 zz990099
# SPDX-License-Identifier: Apache-2.0

"""Recording contracts, independent of ROS and Gazebo installation."""

import csv
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
import unittest

from tracking_quality import evaluate
from trajectory_recording import local_pose
from trajectory_recording import path_error
from trajectory_recording import Recording
from trajectory_scenarios import BENCHMARK_CASES
from trajectory_scenarios import ordered_checkpoints
from trajectory_scenarios import PATHS
from trajectory_scenarios import scaled_path
from trajectory_speed import observed_speeds


def pose(x, y, angle):
    return NS(position=NS(x=x, y=y), orientation=NS(w=math.cos(angle / 2), z=math.sin(angle / 2)))


def observation(x, y, angle, seconds):
    return NS(header=NS(stamp=NS(sec=seconds, nanosec=0)), pose=NS(pose=pose(x, y, angle)))


class RecordingTests(unittest.TestCase):
    def test_observed_average_includes_stops_and_return_distance(self):
        rows = [
            {'sim_time_s': t, 'truth_x_m': x, 'truth_y_m': 0}
            for t, x in [(0, 0), (1, 0), (2, 1), (3, 0)]
        ]
        speeds, average, length, duration = observed_speeds(rows)
        self.assertAlmostEqual(length, 2.0)
        self.assertAlmostEqual(duration, 3.0)
        self.assertAlmostEqual(average, 2 / 3)
        self.assertEqual(speeds[0], 0.0)
        with self.assertRaises(ValueError):
            observed_speeds([rows[0], rows[0]])

    def test_user_tracking_tolerances(self):
        metadata = {
            'scenario': 'straight',
            'reference': [(0, 0, 0), (12, 0, 0)],
            'samples': 100,
            'path_rms_m': 0.08,
            'path_peak_m': 0.10,
            'heading_rms_rad': 0.08,
            'heading_peak_rad': 0.15,
            'final_position_error_m': 0.05,
            'final_yaw_error_rad': math.radians(5),
            'stopped_fraction': 0.2,
            'wall_duration_s': 20.0,
            'max_request_linear_rate': 0.9,
            'max_request_angular_rate': 1.3,
            'compute_p99_ms': 20.0,
            'nonincreasing_command_stamps': 0,
            'chassis_faults_after_motion': 0,
        }
        self.assertEqual(evaluate(metadata)[1], [])
        timing = dict(
            metadata, wall_duration_s=80.0, compute_p99_ms=65.0, max_request_linear_rate=1.12
        )
        _, failures, warnings = evaluate(timing)
        self.assertEqual(failures, [])
        self.assertEqual(len(warnings), 3)
        for key, value in [
            ('path_peak_m', 0.1001),
            ('final_position_error_m', 0.0501),
            ('nonincreasing_command_stamps', 1),
            ('chassis_faults_after_motion', 1),
            ('final_yaw_error_rad', math.radians(5.01)),
        ]:
            bad = dict(metadata, **{key: value})
            self.assertTrue(any(key in failure for failure in evaluate(bad)[1]))

    def test_long_paths_preserve_heading_and_ordered_vertices(self):
        for name in BENCHMARK_CASES:
            points = scaled_path(name, 12.0)
            length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))
            if name == 'spin':
                self.assertEqual(points, PATHS[name])
                continue
            self.assertAlmostEqual(length, 12.0)
            self.assertAlmostEqual(points[-1][2], PATHS[name][-1][2])
            self.assertLessEqual(
                max(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:])),
                0.050001,
            )
        loop = scaled_path('closed_loop', 12.0)
        for vertex in [(3.0, 0.0, 0.0), (3.0, 3.0, 0.0), (0.0, 3.0, 0.0)]:
            self.assertIn(vertex, loop)
        self.assertIn((6.0, 0.0, 0.0), scaled_path('out_and_back', 12.0))

    def test_execution_stream_and_startup_wait_are_distinct_from_tracking_stops(self):
        with TemporaryDirectory() as temporary:
            record = Recording(
                temporary, 'straight', [(0, 0, 0), (1, 0, 0)], 42, pose(0, 0, 0), pose(0, 0, 0), 2
            )
            velocity = NS(linear=NS(x=0.1, y=0.0), angular=NS(z=0.0))
            state = NS(
                header=NS(stamp=NS(sec=2, nanosec=0)),
                feedback_stamp=NS(sec=2, nanosec=0),
                command_stamp=NS(sec=2, nanosec=0),
                command_sequence=1,
                execution=3,
                fault=0,
                generator_valid=True,
                requested_velocity=velocity,
                steering_angles=[0.0] * 4,
                wheel_speeds=[0.0] * 4,
                target_steering=[0.0] * 4,
                target_wheel_speeds=[0.0] * 4,
            )
            record.command(NS(header=state.header, twist=velocity), 2.01)
            record.execution(state)
            state.fault = 1
            record.execution(state)
            self.assertEqual(record.chassis_faults_after_motion, 0)
            state.fault = 0
            state.header.stamp = NS(sec=2, nanosec=20000000)
            state.execution = 0
            record.execution(state)
            for t, speed in [(2, 0.0), (3, 1.0), (4, 0.0)]:
                state.wheel_speeds = [speed] * 4
                obs = observation(0.1 * (t - 2), 0, 0, t)
                record.wheel_odometry(obs)
                record.observe([obs])
                state.header.stamp = NS(sec=t, nanosec=0)
                record.execution(state)
                if speed:
                    state.fault = 1
                    record.execution(state)
            record.close(False, 'partial diagnostic example', [])
            self.assertEqual(record.metadata['initial_wait_to_motion_s'], 1.0)
            self.assertAlmostEqual(record.metadata['execution_duration_s']['presteering'], 0.02)
            self.assertEqual(record.metadata['tracking_stopped_fraction'], 0.5)
            self.assertAlmostEqual(record.metadata['stopped_fraction'], 2 / 3)
            self.assertEqual(record.metadata['chassis_faults_after_motion'], 1)
            with (Path(temporary) / 'execution.csv').open() as file:
                rows = list(csv.DictReader(file))
            self.assertEqual(rows[0]['command_sequence'], '1')
            self.assertEqual(rows[0]['target_steering_rad_fl'], '0.0')
            with (Path(temporary) / 'commands.csv').open() as file:
                commands = list(csv.DictReader(file))
            self.assertEqual(float(commands[0]['observer_stamp_s']), 2.01)

    def test_backlog_uses_causal_chassis_stamps_and_flushes_tail(self):
        with TemporaryDirectory() as temporary:
            record = Recording(
                temporary, 'straight', [(0, 0, 0), (1, 0, 0)], 42, pose(0, 0, 0), pose(0, 0, 0), 1
            )

            def send(t, speed):
                source = NS(sec=t, nanosec=0)
                record.execution(NS(
                    header=NS(stamp=source), command_stamp=source, feedback_stamp=source,
                    command_sequence=t, execution=0, fault=0, generator_valid=True,
                    requested_velocity=NS(linear=NS(x=speed, y=0), angular=NS(z=0)),
                    steering_angles=[0] * 4, wheel_speeds=[speed] * 4,
                    target_steering=[0] * 4, target_wheel_speeds=[speed] * 4,
                ))

            send(2, 0)
            send(4, 1)
            truth = [observation(0, 0, 0, t) for t in range(1, 7)]
            record.observe(truth)
            send(5, 0)
            record.close(False, 'interrupted', [])
            with (Path(temporary) / 'trajectory.csv').open() as file:
                rows = list(csv.DictReader(file))
            self.assertEqual([r['chassis_stamp_s'] for r in rows],
                             ['', '2.0', '2.0', '4.0', '5.0', '5.0'])
            self.assertEqual(record.metadata['unmatched_chassis_samples'], 1)
            self.assertEqual(record.metadata['max_chassis_age_s'], 1)
            self.assertAlmostEqual(record.metadata['stopped_fraction'], 4 / 5)

    def test_request_slew_uses_publication_stamps(self):
        with TemporaryDirectory() as temporary:
            record = Recording(
                temporary, 'straight', [(0, 0, 0), (1, 0, 0)], 42, pose(0, 0, 0), pose(0, 0, 0), 2
            )

            def command(nanoseconds, vx, wz):
                return NS(
                    header=NS(stamp=NS(sec=2, nanosec=nanoseconds)),
                    twist=NS(linear=NS(x=vx, y=0.0), angular=NS(z=wz)),
                )

            record.command(command(0, 0.0, 0.0), 2.04)
            record.command(command(50000000, 0.04, 0.06), 2.30)
            record.command(command(50000000, 0.0, 0.0), 2.31)
            record.command(command(49999999, 0.0, 0.0), 2.32)
            record.close(False, 'publication-only audit', [])
            self.assertAlmostEqual(record.max_request_linear_rate, 0.8)
            self.assertAlmostEqual(record.max_request_angular_rate, 1.2)
            self.assertEqual(record.max_feedback_linear_rate, 0.0)
            self.assertEqual(record.metadata['nonincreasing_command_stamps'], 2)

    def test_restamped_stop_breaks_the_request_slew_interval(self):
        with TemporaryDirectory() as temporary:
            record = Recording(
                temporary, 'straight', [(0, 0, 0), (1, 0, 0)], 42, pose(0, 0, 0), pose(0, 0, 0), 2
            )
            for ns, vx in [(0, 0.5), (1_000, 0.0), (15_000_000, 0.6), (65_000_000, 0.64)]:
                command = NS(
                    header=NS(stamp=NS(sec=2, nanosec=ns)),
                    twist=NS(linear=NS(x=vx, y=0.0), angular=NS(z=0.0)),
                )
                record.command(command, 2.0)
            record.close(False, 'command audit', [])
            self.assertAlmostEqual(record.max_request_linear_rate, 0.8)
            self.assertEqual(record.metadata['restamped_stops'], 1)
            self.assertEqual(record.metadata['nonincreasing_command_stamps'], 0)
            with (Path(temporary) / 'commands.csv').open() as file:
                self.assertEqual(
                    [row['restamped_stop'] for row in csv.DictReader(file)], ['0', '1', '0', '0']
                )

    def test_odometry_uses_source_time_even_for_a_batched_truth_callback(self):
        with TemporaryDirectory() as temporary:
            record = Recording(
                temporary, 'straight', [(0, 0, 0), (1, 0, 0)], 42, pose(0, 0, 0), pose(0, 0, 0), 1
            )
            for t in (1, 4, 2):
                record.wheel_odometry(observation(t, 0, 0, t))
            record.observe([observation(0, 0, 0, t) for t in (1, 3)])
            record.close(False, 'partial', [])
            with (Path(temporary) / 'trajectory.csv').open() as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual([float(r['odom_time_s']) for r in rows], [1, 2])
            self.assertEqual([float(r['odom_x_m']) for r in rows], [1, 2])

    def test_rotated_coordinate_frames(self):
        x, y, angle = local_pose(pose(10, 21, math.pi), pose(10, 20, math.pi / 2))
        self.assertAlmostEqual(x, 1)
        self.assertAlmostEqual(y, 0)
        self.assertAlmostEqual(angle, math.pi / 2)
        self.assertAlmostEqual(path_error(0.5, 0.2, [(0, 0, 0), (1, 0, 0)]), 0.2)

    def test_partial_failure_preserves_unique_observations(self):
        with TemporaryDirectory() as temporary:
            record = Recording(
                temporary,
                'straight',
                [(0, 0, 0), (1, 0, 0)],
                42,
                pose(0, 0, 0),
                pose(10, 20, math.pi / 2),
                2,
            )
            history = [observation(10, 20, math.pi / 2, 1), observation(10, 20.5, math.pi / 2, 2)]
            odom = observation(0.5, 0, 0, 2)
            record.wheel_odometry(odom)
            record.observe(history)
            record.observe(history)
            record.close(False, 'test interruption', [10, 20])
            with (Path(temporary) / 'trajectory.csv').open() as file:
                rows = list(csv.DictReader(file))
            self.assertEqual(len(rows), 1)
            self.assertAlmostEqual(float(rows[0]['truth_x_m']), 0.5)
            self.assertAlmostEqual(float(rows[0]['truth_y_m']), 0)
            result = json.loads((Path(temporary) / 'result.json').read_text())
            self.assertEqual(result['status'], 'failed')
            self.assertEqual(result['samples'], 1)
            self.assertAlmostEqual(result['final_position_error_m'], 0.5)

    def test_endpoint_success_cannot_hide_bad_tracking(self):
        metadata = {
            'scenario': 'straight',
            'reference': [(0, 0, 0), (1, 0, 0)],
            'samples': 100,
            'path_rms_m': 0.01,
            'path_peak_m': 0.02,
            'heading_rms_rad': 0.01,
            'heading_peak_rad': 0.02,
            'final_position_error_m': 0.01,
            'final_yaw_error_rad': 0.01,
            'stopped_fraction': 0.2,
            'wall_duration_s': 5.0,
            'max_request_linear_rate': 0.9,
            'max_request_angular_rate': 1.3,
            'compute_p99_ms': 20.0,
            'nonincreasing_command_stamps': 0,
            'chassis_faults_after_motion': 0,
        }
        self.assertEqual(evaluate(metadata)[1], [])
        metadata['path_peak_m'] = 0.19
        self.assertTrue(any('path_peak_m' in value for value in evaluate(metadata)[1]))

    def test_required_initial_directions_and_dense_curves(self):
        self.assertEqual(len(BENCHMARK_CASES), 32)
        self.assertEqual(PATHS['crab'][-1], (0, 0.8, 0))
        self.assertEqual(PATHS['reverse'][-1], (-0.8, 0, 0))
        self.assertGreater(len(PATHS['smooth_s']), 30)
        ys = [p[1] for p in PATHS['smooth_s']]
        self.assertGreater(max(ys), 0.2)
        self.assertLess(min(ys), -0.2)

    def test_complex_paths_preserve_route_order_and_rotations(self):
        self.assertEqual(len(set(BENCHMARK_CASES)), 32)
        for name in BENCHMARK_CASES:
            points = scaled_path(name, 12.0)
            self.assertTrue(all(math.isfinite(v) for p in points for v in p))
            self.assertAlmostEqual(points[0][0], 0.0)
            self.assertAlmostEqual(points[0][1], 0.0)
            checkpoints = ordered_checkpoints(points)
            self.assertEqual(len(checkpoints), 0 if name == 'spin' else 15)
        for name in ('circle_cw', 'circle_ccw', 'figure_eight', 'cloverleaf', 'rounded_rectangle'):
            points = scaled_path(name, 12.0)
            self.assertLess(math.hypot(points[-1][0], points[-1][1]), 1e-8)
            self.assertTrue(any(math.hypot(x, y) > 0.5 for x, y in ordered_checkpoints(points)))
        self.assertAlmostEqual(PATHS['circle_cw'][-1][2], -2 * math.pi)
        self.assertAlmostEqual(PATHS['circle_ccw'][-1][2], 2 * math.pi)
        self.assertAlmostEqual(PATHS['heading_sweep'][-1][2], math.pi)
        out_and_back = ordered_checkpoints([(0, 0), (6, 0), (0, 0)])
        self.assertEqual(out_and_back[:2], [(0.75, 0.0), (1.5, 0.0)])
        self.assertEqual(out_and_back[-1], (0.75, 0.0))


if __name__ == '__main__':
    unittest.main()
