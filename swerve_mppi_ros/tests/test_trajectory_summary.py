# Copyright 2026 zz990099
# SPDX-License-Identifier: Apache-2.0

"""Round verdicts are independent of rendering and ROS."""

import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from recording_coverage import check_braking
from recording_coverage import coverage
import run_long_route
from trajectory_summary import PLOT_COLUMNS
from trajectory_summary import read_case
from trajectory_summary import require_case


class SummaryTests(unittest.TestCase):
    def setUp(self):
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.case = Path(temporary.name) / 'straight'
        self.case.mkdir()
        self.csv = self.case / 'trajectory.csv'
        self.csv.write_text(','.join(PLOT_COLUMNS) + '\n1,0.75,0,0,0,0\n2,1,0,0,1,0\n')
        self.result = self.case / 'result.json'
        self.data = {
            'scenario': 'straight',
            'reference': [[0, 0, 0], [1, 0, 0]],
            'samples': 2,
            'status': 'passed',
            'quality_failures': [],
            'goal_success': True,
            'nav2_goal_success': True,
            'ordered_checkpoints_total': 1,
            'ordered_checkpoints_visited': 1,
            'wall_duration_s': 1,
            'path_peak_m': 0,
            'path_rms_m': 0,
            'final_position_error_m': 0,
            'final_yaw_error_rad': 0,
        }
        self.result.write_text(json.dumps(self.data))

    def test_engineering_failure_and_cleanup_override_tracking(self):
        self.assertEqual(read_case(self.case)[0]['status'], 'passed')
        for filename, report in [
            ('cleanup.json', {'remaining_pids': [123]}),
            ('resources.json', {'runner_failure': 'TimeoutError'}),
            ('result.json', dict(self.data, quality_failures=['stopped_fraction=0.584'])),
        ]:
            path = self.case / filename
            path.write_text(json.dumps(report))
            data, _ = read_case(self.case)
            self.assertTrue(data['tracking_passed'])
            self.assertEqual(data['status'], 'failed')
            path.unlink()

    def test_raw_geometry_overrides_saved_pass(self):
        self.csv.write_text(self.csv.read_text().replace('2,1,0', '2,2,0'))
        self.assertEqual(read_case(self.case)[0]['status'], 'incomplete')

    def test_partial_case_is_never_green(self):
        for content in ['{', '[]', '{"status":"running","scenario":"straight"}',
                        json.dumps(dict(self.data, path_peak_m=None))]:
            self.result.write_text(content)
            data, samples = read_case(self.case)
            self.assertEqual(data['status'], 'incomplete')
            self.assertEqual(len(samples), 2)
        self.result.unlink()
        self.assertEqual(len(read_case(self.case)[1]), 2)
        self.result.write_text(json.dumps(self.data))
        self.csv.write_text(self.csv.read_text() + '3,4')
        data, samples = read_case(self.case)
        self.assertEqual(data['status'], 'incomplete')
        self.assertEqual(len(samples), 2)
        self.csv.unlink()
        self.assertEqual(read_case(self.case)[0]['status'], 'incomplete')


class CoverageTests(unittest.TestCase):
    def setUp(self):
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.case = Path(temporary.name)
        self.streams = {
            'commands': 'command_stamp_s,vx_m_s,vy_m_s,wz_rad_s\n1,0,0,1\n1.05,0,0,0\n',
            'diagnostics': 'stamp_s,compute_ms\n1,30\n1.05,22\n',
            'wheel_odometry': 'stamp_s,x_m,y_m,yaw_rad\n1,0,0,0\n1.05,0,0,0\n',
            'execution': (
                'chassis_stamp_s,feedback_stamp_s,command_stamp_s,command_sequence,fault,'
                'wheel_rad_s_fl,wheel_rad_s_fr,wheel_rad_s_rl,wheel_rad_s_rr\n'
                '1,0.95,1,1,0,1,1,1,1\n1.05,1.05,1.05,2,0,0,0,0,0\n'
            ),
            'trajectory': (
                'sim_time_s,chassis_stamp_s,feedback_stamp_s,odom_time_s,odom_x_m,odom_y_m,'
                'odom_yaw_rad,command_stamp_s,peak_wheel_rad_s,requested_vx_m_s,'
                'requested_vy_m_s,requested_wz_rad_s,truth_x_m,truth_y_m,truth_yaw_rad\n'
                '1,1,0.95,1,0,0,0,1,1,0,0,1,0,0,0\n'
                '1.05,1.05,1.05,1.05,0,0,0,1.05,0,0,0,0,0.01,0,0\n'
            ),
        }
        self.origin = {'x': 0, 'y': 0, 'yaw': 0}
        for name, content in self.streams.items():
            (self.case / (name + '.csv')).write_text(content)

    def test_motion_requires_complete_streams(self):
        self.assertAlmostEqual(coverage(self.case, self.origin)['motion_max_age_s'], 0.05)
        for name, content in self.streams.items():
            path = self.case / (name + '.csv')
            for damage in ['', content.splitlines()[0], content.replace('1.05', '2')]:
                with self.subTest(name=name, damage=damage):
                    path.write_text(damage)
                    with self.assertRaises(ValueError):
                        coverage(self.case, self.origin)
            path.write_text(content)

    def test_stale_missing_future_and_nonfinite_feedback(self):
        for value in ['0.949', '', '1.01', 'nan']:
            (self.case / 'trajectory.csv').write_text(
                self.streams['trajectory'].replace('0.95', value)
            )
            with self.assertRaises(ValueError):
                coverage(self.case, self.origin)

    def test_cancel_allows_quiet_controller_but_requires_plant_and_stop(self):
        for name, row in [('commands', '1.02,0,0,1'), ('diagnostics', '1.02,30')]:
            content = self.streams[name].replace('1.05,', row + '\n1.05,')
            self.streams[name] = content
            (self.case / (name + '.csv')).write_text(content)
        for i in range(1, 5):
            t = 1.05 + i * 0.15
            for name, tail in [
                ('execution', f',{t},1.05,2,0,0,0,0,0'), ('wheel_odometry', ',0,0,0'),
                ('trajectory', f',{t},{t},{t},0,0,0,1.05,0,0,0,0,0.01,0,0'),
            ]:
                with (self.case / (name + '.csv')).open('a') as stream:
                    stream.write(f'{t}{tail}\n')
        self.assertEqual(coverage(self.case, self.origin, 1.04)['truth_samples'], 6)
        with self.assertRaises(ValueError):
            coverage(self.case, self.origin)
        commands = self.case / 'commands.csv'
        commands.write_text(commands.read_text().replace('1.05,0', '1.05,1'))
        with self.assertRaises(ValueError):
            coverage(self.case, self.origin, 1.04)
        commands.write_text(self.streams['commands'])
        (self.case / 'execution.csv').write_text(self.streams['execution'])
        with self.assertRaises(ValueError):
            coverage(self.case, self.origin, 1.04)

    def test_raw_stream_disagreement(self):
        for name, before, after in [
            ('execution', '0.95', '0.45'),
            ('execution', '1.05,2,0', '1,2,0'),
            ('execution', '1.05,2,0', '1.05,1,0'),
            ('wheel_odometry', '1.05,0,0,0', '1.05,10,0,0'),
            ('wheel_odometry', '1.05,0,0,0', '1.05,0,0,0.5'),
            ('commands', '1,0,0,1', '1,0,0,2'),
        ]:
            path = self.case / (name + '.csv')
            content = self.streams[name]
            path.write_text(content.replace(before, after))
            with self.subTest(stream=name, change=after), self.assertRaises(ValueError):
                coverage(self.case, self.origin)
            path.write_text(content)

    def test_zero_refresh_until_standstill(self):
        zero = (0, 0, 0)
        times = [1, 1.05, 1.15, 1.25, 1.35]
        requests = dict.fromkeys(times, zero)
        requests[1] = (0.3, 0, 0)
        peaks = [1, 0.8, 0.6, 0.2, 0]
        check_braking(1.04, requests, times, times, times, peaks)
        for bad in [
            {**requests, 1.15: (0.2, 0, 0)},
            {1: requests[1], 1.35: zero},
            {t: v for t, v in requests.items() if t != 1.15},
        ]:
            with self.assertRaises(ValueError):
                check_braking(1.04, bad, times, times, times, peaks)
        with self.assertRaises(ValueError):
            check_braking(1.04, requests, times, times, [1] * 5, peaks)
        with self.assertRaises(ValueError):
            check_braking(1.04, requests, times, times, [1, 1.05, 1.05, 1.25, 1.35], peaks)

    def test_strict_case_requires_all_reports_and_raw_streams(self):
        case = self.case / 'straight'
        case.mkdir()
        for path in self.case.glob('*.csv'):
            path.rename(case / path.name)
        data = {
            'scenario': 'straight', 'recording_version': 2, 'status': 'passed',
            'reference': [[0, 0, 0], [0.01, 0, 0]], 'samples': 2,
            'quality_failures': [], 'goal_success': True, 'nav2_goal_success': True,
            'ordered_checkpoints_total': 0, 'ordered_checkpoints_visited': 0,
            'path_rms_m': 0, 'path_peak_m': 0, 'wall_duration_s': 1,
            'final_position_error_m': 0, 'final_yaw_error_rad': 0, 'stopped_fraction': 0.5,
            'chassis_faults_after_motion': 0, 'nonincreasing_command_stamps': 0,
            'origins': {'odom': self.origin}, 'coverage': coverage(case, self.origin),
        }
        for name, value in [
            ('result', data), ('startup', {'stage': 'ready'}),
            ('resources', {}), ('cleanup', {'remaining_pids': []}),
        ]:
            (case / (name + '.json')).write_text(json.dumps(value))
        require_case(case)
        for path in list(case.iterdir()):
            content = path.read_bytes()
            path.unlink()
            with self.subTest(path=path.name), self.assertRaises(RuntimeError):
                require_case(case)
            path.write_bytes(content)

    def test_long_route_checks_child_output(self):
        argv = ['long', '--chassis-root', str(self.case), '--output', str(self.case / 'long')]
        with (
            patch.object(sys, 'argv', argv),
            patch.dict('os.environ', GITHUB_SHA='test'),
            patch('run_gazebo.run_case'),
            self.assertRaisesRegex(RuntimeError, 'invalid recording'),
        ):
            run_long_route.main()
