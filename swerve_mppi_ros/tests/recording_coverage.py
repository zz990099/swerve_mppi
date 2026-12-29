# Copyright 2026 zz990099
# SPDX-License-Identifier: Apache-2.0

"""Check persisted streams in simulation time, including both ends of motion."""

import csv
import math

MAX_AGE = 0.05
MAX_GAP = 0.25
EPSILON = 1e-9


def rows(directory, name, *fields):
    with (directory / (name + '.csv')).open(newline='') as stream:
        reader = csv.reader(stream, strict=True)
        header = next(reader, [])
        indices = [header.index(field) for field in fields]
        for row in reader:
            if len(row) != len(header):
                raise ValueError(f'truncated {name} row')
            yield [row[i] for i in indices]


def number(value):
    result = float(value)
    if not math.isfinite(result):
        raise ValueError('nonfinite stream value')
    return result


def coverage(directory):
    commands = []
    start = None
    for row in rows(directory, 'commands', 'command_stamp_s', 'vx_m_s', 'vy_m_s', 'wz_rad_s'):
        stamp, vx, vy, wz = map(number, row)
        commands.append(stamp)
        if start is None and (vx or vy or wz):
            start = stamp
    if start is None:
        raise ValueError('no motion commands')
    diagnostics = []
    for stamp, compute in rows(directory, 'diagnostics', 'stamp_s', 'compute_ms'):
        if number(compute) < 0:
            raise ValueError('negative compute time')
        diagnostics.append(number(stamp))
    execution = []
    wheels = [f'wheel_rad_s_{wheel}' for wheel in ('fl', 'fr', 'rl', 'rr')]
    for row in rows(directory, 'execution', 'chassis_stamp_s', *wheels):
        stamp = number(row[0])
        execution.append(stamp)
        if max(map(abs, map(number, row[1:]))) >= 0.05:
            start = min(start, stamp)
    truth = []
    max_age = 0.0
    for row in rows(directory, 'trajectory', 'sim_time_s', 'chassis_stamp_s', 'feedback_stamp_s'):
        stamp = number(row[0])
        if stamp < start:
            continue
        truth.append(stamp)
        for source in row[1:]:
            age = stamp - number(source)
            if age < -EPSILON or age > MAX_AGE + EPSILON:
                raise ValueError(f'invalid chassis or feedback age {age:.6f} s at {stamp}')
            max_age = max(max_age, age)
    if len(truth) < 2:
        raise ValueError('insufficient truth during motion')
    end = max(truth[-1], commands[-1], diagnostics[-1] if diagnostics else start)
    result = {'motion_max_age_s': max_age}
    streams = {
        'commands': commands, 'diagnostics': diagnostics, 'execution': execution, 'truth': truth,
    }
    for name, stamps in streams.items():
        active = [t for t in stamps if start <= t <= end]
        if len(active) < 2:
            raise ValueError(f'insufficient {name} during motion')
        times = [start, *sorted(active), end]
        gap = max(b - a for a, b in zip(times, times[1:]))
        if gap > MAX_GAP + EPSILON:
            raise ValueError(f'{name} gap {gap:.6f} s during motion')
        result[name + '_samples'] = len(active)
        result[name + '_max_gap_s'] = gap
    return result
