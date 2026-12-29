# Copyright 2026 zz990099
# SPDX-License-Identifier: Apache-2.0

"""Round verdicts are independent of rendering and ROS."""

import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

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
