# Copyright 2026 zz990099
# SPDX-License-Identifier: Apache-2.0

"""Run isolated physical acceptance with bounded process-group cleanup."""

import argparse
from contextlib import contextmanager
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid

import psutil
import yaml


def track_children(roots, tracked):
    for root in roots:
        if root.poll() is None:
            try:
                tracked.update(psutil.Process(root.pid).children(recursive=True))
            except psutil.NoSuchProcess:
                pass


def live_processes(roots, tracked):
    # A launch leader can exit before its group. Both Popen calls own a
    # separate session. Also retain previously observed detached descendants.
    track_children(roots, tracked)
    sessions = {root.pid for root in roots}
    for pid in psutil.pids():
        try:
            if os.getsid(pid) in sessions:
                tracked.add(psutil.Process(pid))
        except (ProcessLookupError, psutil.NoSuchProcess):
            pass
    live = []
    for process in tracked:
        try:
            if process.is_running() and process.status() != psutil.STATUS_ZOMBIE:
                live.append(process)
        except psutil.NoSuchProcess:
            pass
    return live


def stop_case(roots, tracked, logs):
    start = time.monotonic()
    stages = []
    live = live_processes(roots, tracked)
    for sig, grace in ((signal.SIGINT, 5), (signal.SIGTERM, 3), (signal.SIGKILL, 2)):
        if not live:
            break
        stages.append(sig.name)
        # Launch forwards SIGINT to direct children. The Gazebo CLI can
        # start a separate server below that level, so signal it directly.
        leaders = {root.pid for root in roots if root.poll() is None}
        for process in live:
            try:
                if sig == signal.SIGINT and process.ppid() in leaders:
                    continue
                # psutil checks process identity before sending each signal.
                process.send_signal(sig)
            except psutil.NoSuchProcess:
                pass
        deadline = time.monotonic() + grace
        while True:
            live = live_processes(roots, tracked)
            if not live or time.monotonic() >= deadline:
                break
            time.sleep(0.05)
    # A disappearing task may already be a zombie before waitpid can
    # collect its status. Reap both direct children before reporting success.
    remaining = {process.pid for process in live}
    for root in roots:
        try:
            root.wait(timeout=0.5)
            remaining.discard(root.pid)
        except subprocess.TimeoutExpired:
            remaining.add(root.pid)
    report = {
        'elapsed_s': time.monotonic() - start,
        'signals': stages,
        'exit_codes': {root.pid: root.returncode for root in roots},
        'remaining_pids': sorted(remaining),
    }
    (logs / 'cleanup.json').write_text(json.dumps(report, indent=2) + '\n')
    print(f'Case cleanup: {report}', flush=True)
    if remaining:
        # Do not let the ordinary per-case error handler continue a dirty round.
        raise ChildProcessError(f'CLEANUP_FAILED: {report}')


def shm_usage():
    try:
        return psutil.disk_usage('/dev/shm')._asdict()
    except FileNotFoundError:
        return None


@contextmanager
def deferred_interrupt():
    # Never interrupt Popen before it returns its handle, or interrupt teardown.
    received = None

    def request_exit(signum, frame):
        nonlocal received
        received = received or signum

    def check():
        if received is not None:
            raise SystemExit(128 + received)

    previous = {sig: signal.signal(sig, request_exit) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        yield check
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)
        check()


def run_case(
    chassis_root,
    logs,
    scenario,
    seed=None,
    record=False,
    minimum_length=0.0,
    max_speed=None,
    path_frame='odom',
    timeout_s=200.0,
    probe_script=None,
    domain_id=None,
):
    logs.mkdir(parents=True, exist_ok=True)
    launch_options = ['controller_autostart:=false']
    if path_frame == 'map':
        launch_options.extend(
            ['publish_ground_truth_map_tf:=true', 'x:=2.0', 'y:=-1.0', 'yaw:=0.4']
        )
    probe_options = ['--path-frame', path_frame, '--start-controller']
    if seed is not None or max_speed is not None:
        config = yaml.safe_load(
            (Path(__file__).parents[1] / 'config' / 'controller.yaml').read_text()
        )
        if seed is not None:
            config['controller_server']['ros__parameters']['FollowPath']['seed'] = seed
        if max_speed is not None:
            follow = config['controller_server']['ros__parameters']['FollowPath']
            follow.update(max_speed=max_speed, physical_linear_speed=max_speed)
            chassis = yaml.safe_load(
                (chassis_root / 'swerve_gazebo_sim/config/swerve.yaml').read_text()
            )
            chassis['control']['max_linear_speed'] = max_speed
            chassis_path = (logs / 'chassis.yaml').resolve()
            chassis_path.write_text(yaml.safe_dump(chassis))
            launch_options.append(f'chassis_config:={chassis_path}')
        parameters = (logs / 'parameters.yaml').resolve()
        parameters.write_text(yaml.safe_dump(config))
        launch_options.append(f'parameters:={parameters}')
        if seed is not None:
            probe_options.extend(['--seed', str(seed)])
    probe_options.extend(['--min-path-length', str(minimum_length)])
    if record:
        probe_options.extend(['--output', str(logs.resolve())])
    environment = dict(os.environ, GZ_PARTITION='mppi_' + uuid.uuid4().hex)
    if domain_id is not None:
        environment['ROS_DOMAIN_ID'] = str(domain_id)
    resources = {
        'domain': environment.get('ROS_DOMAIN_ID', '0'),
        'partition': environment['GZ_PARTITION'],
        'rmw': environment.get('RMW_IMPLEMENTATION'),
        'shm_before': shm_usage(),
    }
    print(f'Case environment: {resources}', flush=True)
    simulation = probe = None
    descendants = set()
    with deferred_interrupt() as check_exit:
        try:
            with (
                (logs / 'gazebo.log').open('w') as sim_log,
                (logs / 'tracking.log').open('w') as tracking_log,
            ):
                simulation = subprocess.Popen(
                    [
                        'ros2',
                        'launch',
                        'swerve_mppi_ros',
                        'demo.launch.py',
                        'headless:=true',
                        'publish_ground_truth:=true',
                        *launch_options,
                    ],
                    stdout=sim_log,
                    stderr=subprocess.STDOUT,
                    env=environment,
                    start_new_session=True,
                )
                check_exit()
                probe = subprocess.Popen(
                    [
                        sys.executable,
                        '-u',
                        str(probe_script or Path(__file__).with_name('gazebo_tracking.py')),
                        '--chassis-root',
                        str(chassis_root),
                        '--scenario',
                        scenario,
                        *probe_options,
                    ],
                    stdout=tracking_log,
                    stderr=subprocess.STDOUT,
                    env=environment,
                    start_new_session=True,
                )
                deadline = time.monotonic() + timeout_s
                while probe.poll() is None:
                    check_exit()
                    track_children((simulation, probe), descendants)
                    if simulation.poll() is not None:
                        raise RuntimeError(f'PROCESS_EXITED: launch={simulation.returncode}')
                    if time.monotonic() > deadline:
                        raise TimeoutError(f'Physical acceptance exceeded {timeout_s:g} seconds')
                    time.sleep(0.2)
                if probe.returncode:
                    raise RuntimeError(f'Physical acceptance failed: {probe.returncode}')
        except BaseException as error:
            resources['runner_failure'] = f'{type(error).__name__}: {error}'
            raise
        finally:
            roots = [root for root in (probe, simulation) if root is not None]
            try:
                stop_case(roots, descendants, logs)
            finally:
                resources['shm_after'] = shm_usage()
                (logs / 'resources.json').write_text(json.dumps(resources, indent=2) + '\n')
            for name in ('tracking.log', 'gazebo.log'):
                file = logs / name
                if file.exists():
                    content = file.read_text()
                    if name == 'gazebo.log' and (probe is None or probe.returncode != 0):
                        print(content, flush=True)
                    else:
                        print(f'{name}:\n{content[-12000:]}', flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--chassis-root', required=True)
    parser.add_argument('--logs', type=Path, required=True)
    parser.add_argument('--cancel-only', action='store_true')
    args = parser.parse_args()
    from trajectory_summary import require_case

    failures = []
    scenarios = (
        'straight',
        'crab',
        'reverse',
        'spin',
        'final_yaw',
        'curve',
        'out_and_back',
        'closed_loop',
        'combined',
        's_curve',
        'cancel',
    )
    for scenario in ('cancel',) if args.cancel_only else scenarios:
        print(f'Independent physical scenario: {scenario}', flush=True)
        try:
            run_case(
                args.chassis_root, args.logs / scenario, scenario, seed=42, record=True,
                path_frame='map' if args.cancel_only else 'odom',
            )
            require_case(args.logs / scenario)
        except (RuntimeError, TimeoutError) as error:
            failures.append(scenario)
            print(f'FAIL {scenario}: {error}', flush=True)
    if failures:
        raise RuntimeError(f'Physical scenarios failed: {failures}')


if __name__ == '__main__':
    main()
