# Copyright 2026 zz990099
# SPDX-License-Identifier: Apache-2.0

"""Read one recording without letting a damaged case hide the rest of a round."""

import csv
import json
import math

from recording_coverage import coverage
from tracking_quality import evaluate
from tracking_quality import TRACKING_LIMITS
from trajectory_recording import path_error
from trajectory_scenarios import ordered_checkpoints

PLOT_COLUMNS = ('sim_time_s', 'truth_x_m', 'truth_y_m', 'truth_yaw_rad', 'odom_x_m', 'odom_y_m')


def audit_metrics(data, samples):
    points = data['reference']
    errors = [path_error(s['truth_x_m'], s['truth_y_m'], points) for s in samples]
    gx, gy, ga = points[-1]
    last = samples[-1]
    actual = {
        'path_peak_m': max(errors),
        'path_rms_m': math.sqrt(sum(e * e for e in errors) / len(errors)),
        'final_position_error_m': math.hypot(last['truth_x_m'] - gx, last['truth_y_m'] - gy),
        'final_yaw_error_rad': abs(math.remainder(last['truth_yaw_rad'] - ga, math.tau)),
    }
    if 'recording_version' in data:
        actual['stopped_fraction'] = data['coverage']['stopped_fraction']
    for key, value in actual.items():
        if not math.isclose(value, data[key], abs_tol=1e-9):
            raise ValueError(f'{key} disagrees with raw recording')
    if data['scenario'] == 'cancel':
        return data.get('cancel_success') is True and actual['path_peak_m'] <= (
            TRACKING_LIMITS['path_peak_m']
        )
    checkpoints = ordered_checkpoints(points)
    visited = 0
    for sample in samples:
        if visited < len(checkpoints):
            x, y = checkpoints[visited]
            if math.hypot(x - sample['truth_x_m'], y - sample['truth_y_m']) < 0.2:
                visited += 1
    return (
        data.get('nav2_goal_success') is True
        and data['ordered_checkpoints_total'] == len(checkpoints)
        and data['ordered_checkpoints_visited'] == visited == len(checkpoints)
        and all(actual[k] <= bound for k, bound in TRACKING_LIMITS.items())
    )


def require_case(case):
    data, _ = read_case(case)
    if data['status'] != 'passed' or data.get('recording_version') != 2:
        reason = data.get('recording_error') or data.get('quality_failures') or data['status']
        raise RuntimeError(f'invalid recording {case}: {reason}')


def read_case(case):
    data = {'scenario': case.name}
    samples = []
    # The recorder streams CSV and updates the verdict independently. Either
    # file can survive an interruption that leaves the other one unreadable.
    csv_error = None
    try:
        with (case / 'trajectory.csv').open() as stream:
            for row in csv.DictReader(stream, strict=True):
                if None in row or None in row.values():
                    raise ValueError('truncated trajectory row')
                sample = {k: float(row[k]) for k in PLOT_COLUMNS}
                if not all(map(math.isfinite, sample.values())) or (
                    samples and sample['sim_time_s'] <= samples[-1]['sim_time_s']
                ):
                    raise ValueError('invalid trajectory sample')
                samples.append(sample)
    except (OSError, ValueError, TypeError, KeyError, OverflowError, csv.Error) as error:
        csv_error = str(error)
    complete = False
    try:
        metadata = json.loads((case / 'result.json').read_text())
        if not isinstance(metadata, dict) or metadata.get('scenario') != case.name:
            raise ValueError('missing or inconsistent scenario')
        data.update(metadata)
        points = data['reference']
        if not isinstance(points, list) or not points or not all(
            isinstance(p, list) and len(p) == 3 and all(map(math.isfinite, p)) for p in points
        ):
            raise ValueError('invalid reference')
        if csv_error is not None:
            raise ValueError(csv_error)
        if len(samples) < 2 or len(samples) != data['samples']:
            raise ValueError('incomplete trajectory')
        if data['status'] not in ('passed', 'failed') or not isinstance(
            data['quality_failures'], list
        ):
            raise ValueError('unfinished result')
        metrics = (*TRACKING_LIMITS, 'path_rms_m', 'wall_duration_s')
        if not all(math.isfinite(data[k]) for k in metrics):
            raise ValueError('invalid metrics')
        if 'recording_version' in data:
            cancel = data['cancel_requested_s'] if case.name == 'cancel' else None
            if data['recording_version'] != 2 or data['coverage'] != coverage(
                case, data['origins']['odom'], cancel
            ):
                raise ValueError('recording coverage changed after close')
            if json.loads((case / 'startup.json').read_text())['stage'] != 'ready':
                raise ValueError('incomplete startup')
            if evaluate(data)[1]:
                data['status'] = 'failed'
        tracking = data['goal_success'] is True and audit_metrics(data, samples)
        data['tracking_passed'] = tracking
        complete = True
        resources = case / 'resources.json'
        cleanup = case / 'cleanup.json'
        if 'recording_version' in data and not (resources.is_file() and cleanup.is_file()):
            raise ValueError('missing runner or cleanup report')
        if resources.exists():
            report = json.loads(resources.read_text())
            if not isinstance(report, dict):
                raise ValueError('invalid resource report')
            if report.get('runner_failure'):
                data['runner_failure'] = report['runner_failure']
        if cleanup.exists() and json.loads(cleanup.read_text())['remaining_pids']:
            data['runner_failure'] = 'cleanup failed'
        if not tracking or data['quality_failures'] or data.get('runner_failure'):
            data['status'] = 'failed'
    except (OSError, ValueError, TypeError, KeyError, OverflowError, csv.Error) as error:
        data.update(status='incomplete', recording_error=str(error))
        if not complete:
            data['tracking_passed'] = False
    return data, samples
