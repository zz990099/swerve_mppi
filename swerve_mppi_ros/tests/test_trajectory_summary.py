# Copyright 2026 zz990099
# SPDX-License-Identifier: Apache-2.0

"""Round verdicts are independent of rendering and ROS."""

import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from recording_coverage import coverage
from trajectory_summary import PLOT_COLUMNS
from trajectory_summary import read_case


class SummaryTests(unittest.TestCase):
    def setUp(self):
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.case = Path(temporary.name) / 'straight'
        self.case.mkdir()
        self.csv = self.case / 'trajectory.csv'
        self.csv.write_text(','.join(PLOT_COLUMNS) + '\n1,0,0,0,0,0\n2,1,0,0,1,0\n')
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
            'execution': (
                'chassis_stamp_s,wheel_rad_s_fl,wheel_rad_s_fr,wheel_rad_s_rl,wheel_rad_s_rr\n'
                '1,1,1,1,1\n1.05,0,0,0,0\n'
            ),
            'trajectory': (
                'sim_time_s,chassis_stamp_s,feedback_stamp_s\n0.8,,\n1,1,0.95\n1.05,1.05,1.05\n'
            ),
        }
        for name, content in self.streams.items():
            (self.case / (name + '.csv')).write_text(content)

    def test_motion_requires_complete_streams(self):
        self.assertAlmostEqual(coverage(self.case)['motion_max_age_s'], 0.05)
        for name, content in self.streams.items():
            path = self.case / (name + '.csv')
            for damage in ['', content.splitlines()[0], content.replace('1.05', '2')]:
                with self.subTest(name=name, damage=damage):
                    path.write_text(damage)
                    with self.assertRaises(ValueError):
                        coverage(self.case)
            path.write_text(content)

    def test_stale_missing_future_and_nonfinite_feedback(self):
        for value in ['0.949', '', '1.01', 'nan']:
            (self.case / 'trajectory.csv').write_text(
                self.streams['trajectory'].replace('0.95', value)
            )
            with self.assertRaises(ValueError):
                coverage(self.case)
