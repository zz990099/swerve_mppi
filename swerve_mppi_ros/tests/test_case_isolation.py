# Copyright 2026 zz990099
# SPDX-License-Identifier: Apache-2.0

"""Exercise physical case isolation without launching ROS or Gazebo."""

import contextlib
import io
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import Mock
from unittest.mock import patch

import run_gazebo
import run_trajectory_rounds


class TestCaseIsolation(unittest.TestCase):

    def domains(self, *options):
        with tempfile.TemporaryDirectory() as directory:
            argv = [
                'rounds', '--chassis-root', directory, '--output', directory,
                '--commit', 'test', *options,
            ]
            with (
                patch.object(sys, 'argv', argv),
                patch.dict(sys.modules, plot_trajectories=Mock()),
                patch.object(run_trajectory_rounds, 'run_case') as run,
                patch.object(run_trajectory_rounds, 'verify_round'),
                contextlib.redirect_stdout(io.StringIO()),
                contextlib.redirect_stderr(io.StringIO()),
            ):
                run_trajectory_rounds.main()
                return [call.kwargs['domain_id'] for call in run.call_args_list]

    def test_domain_ranges(self):
        self.assertEqual(self.domains('--domain-base', '40'), list(range(40, 72)))
        self.assertEqual(self.domains('--cases', 'straight'), [None])
        self.assertEqual(
            self.domains('--rounds', '2', '--domain-base', '100', '--cases', 'straight'),
            [100, 101],
        )
        for base in ('-1', '71'):
            with self.assertRaises(SystemExit):
                self.domains('--domain-base', base)

    def test_round_requires_complete_results_even_if_runner_succeeds(self):
        with tempfile.TemporaryDirectory() as directory:
            argv = [
                'rounds', '--chassis-root', directory, '--output', directory,
                '--commit', 'test', '--cases', 'straight',
            ]

            def render(root):
                (root / 'summary.json').write_text(json.dumps({
                    'cases': ['straight'], 'passed': 0, 'tracking_passed': 0,
                    'results': [{'scenario': 'straight', 'status': 'incomplete'}],
                }))

            with (
                patch.object(sys, 'argv', argv),
                patch.dict(sys.modules, plot_trajectories=Mock(plot_round=render)),
                patch.object(run_trajectory_rounds, 'run_case'),
                self.assertRaisesRegex(RuntimeError, 'incomplete'),
            ):
                run_trajectory_rounds.main()

    def test_round_rejects_inconsistent_counts_and_duplicates(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            path = root / 'summary.json'
            cases = ['straight', 'spin']
            results = [
                {'scenario': name, 'status': 'passed', 'quality_failures': [],
                 'tracking_passed': True, 'recording_version': 2,
                 'coverage': {'truth_samples': 10}}
                for name in cases
            ]
            data = {'cases': cases, 'passed': 2, 'tracking_passed': 2, 'results': results}
            path.write_text(json.dumps(data))
            run_trajectory_rounds.verify_round(root, cases)
            for change in [
                {'results': results[:1]}, {'results': results[:1] * 2},
                {'passed': 1}, {'tracking_passed': 1},
            ]:
                path.write_text(json.dumps({**data, **change}))
                with self.assertRaises(RuntimeError):
                    run_trajectory_rounds.verify_round(root, cases)
            path.write_text('{')
            with self.assertRaises(ValueError):
                run_trajectory_rounds.verify_round(root, cases)

    def test_child_environment_and_cleanup(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            launch = root / 'ros2'
            launch.write_text('#!/bin/sh\necho "$ROS_DOMAIN_ID $GZ_PARTITION"\nexec sleep 15\n')
            launch.chmod(0o755)
            probe = root / 'probe.py'
            probe.write_text(
                'import os, time\n'
                'from pathlib import Path\n'
                'print(os.environ["ROS_DOMAIN_ID"], os.environ["GZ_PARTITION"])\n'
                'log = Path(__file__).parent / os.environ["ROS_DOMAIN_ID"] / "gazebo.log"\n'
                'while not log.stat().st_size: time.sleep(0.01)\n'
            )
            partitions = set()
            with patch.dict(
                os.environ, PATH=directory + ':' + os.environ['PATH'], ROS_DOMAIN_ID='83'
            ):
                for domain in (None, 0):
                    logs = root / ('83' if domain is None else str(domain))
                    run_gazebo.run_case(
                        root, logs, 'straight', probe_script=probe, domain_id=domain, timeout_s=5
                    )
                    launch_log = (logs / 'gazebo.log').read_text().strip()
                    self.assertEqual(launch_log, (logs / 'tracking.log').read_text().strip())
                    actual, partition = launch_log.split()
                    self.assertEqual(actual, '83' if domain is None else '0')
                    self.assertEqual(os.environ['ROS_DOMAIN_ID'], '83')
                    partitions.add(partition)
                    report = json.loads((logs / 'cleanup.json').read_text())
                    self.assertFalse(report['remaining_pids'])
                    self.assertNotIn(None, report['exit_codes'].values())
            self.assertEqual(len(partitions), 2)

    def test_termination_reaps_both_sessions(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            launch = root / 'ros2'
            launch.write_text('#!/bin/sh\necho ready\nexec sleep 15\n')
            launch.chmod(0o755)
            probe = root / 'probe.py'
            probe.write_text(
                'import os, signal, time\n'
                'from pathlib import Path\n'
                'while not Path("gazebo.log").stat().st_size: time.sleep(0.01)\n'
                'os.kill(os.getppid(), signal.SIGTERM)\n'
                'time.sleep(15)\n'
            )
            runner = (
                'from pathlib import Path\n'
                'from run_gazebo import run_case\n'
                'run_case(Path("."), Path("."), "straight", probe_script="probe.py")\n'
            )
            result = subprocess.run(
                [sys.executable, '-c', runner], cwd=root, timeout=10,
                env=dict(os.environ, PATH=directory + ':' + os.environ['PATH'],
                         PYTHONPATH=str(Path(__file__).resolve().parent)),
            )
            self.assertEqual(result.returncode, 128 + signal.SIGTERM)
            report = json.loads((root / 'cleanup.json').read_text())
            self.assertFalse(report['remaining_pids'])
            self.assertEqual(len(report['exit_codes']), 2)
            self.assertNotIn(None, report['exit_codes'].values())
            self.assertTrue((root / 'resources.json').exists())

    def test_orphan_after_leader_exit(self):
        with tempfile.TemporaryDirectory() as directory:
            leader = subprocess.Popen(
                ['sh', '-c', 'sleep 15 &'], start_new_session=True
            )
            leader.wait(timeout=3)
            logs = Path(directory)
            run_gazebo.stop_case([leader], set(), logs)
            report = json.loads((logs / 'cleanup.json').read_text())
            self.assertTrue(report['signals'])
            self.assertFalse(report['remaining_pids'])

    def test_interrupt_reaches_nested_server(self):
        # Model a launcher whose wrapper does not forward signals to its server.
        with tempfile.TemporaryDirectory() as directory:
            logs = Path(directory)
            server = (
                'import signal, sys, time\n'
                'signal.signal(signal.SIGINT, lambda *_: sys.exit(0))\n'
                'print("ready", flush=True)\n'
                'time.sleep(15)\n'
            )
            wrapper = (
                'import subprocess, sys\n'
                'sys.exit(subprocess.call([sys.executable, "-c", sys.argv[1]]))\n'
            )
            launch = (
                'import signal, subprocess, sys\n'
                'signal.signal(signal.SIGINT, lambda *_: None)\n'
                'sys.exit(subprocess.call([sys.executable, "-c", *sys.argv[1:]]))\n'
            )
            with subprocess.Popen(
                [sys.executable, '-c', launch, wrapper, server],
                start_new_session=True, stdout=subprocess.PIPE,
            ) as leader:
                self.assertEqual(leader.stdout.readline(), b'ready\n')
                run_gazebo.stop_case([leader], set(), logs)
                self.assertEqual(leader.returncode, 0)
            report = json.loads((logs / 'cleanup.json').read_text())
            self.assertEqual(report['signals'], ['SIGINT'])
