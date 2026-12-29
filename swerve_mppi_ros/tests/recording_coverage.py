# Copyright 2026 zz990099
# SPDX-License-Identifier: Apache-2.0

"""Check persisted streams in simulation time, including both ends of motion."""

from bisect import bisect_right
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


def coverage(directory, cancel_requested=None):
    commands = []
    start = None
    last_motion = None
    for row in rows(directory, 'commands', 'command_stamp_s', 'vx_m_s', 'vy_m_s', 'wz_rad_s'):
        stamp, vx, vy, wz = map(number, row)
        if commands and stamp <= commands[-1]:
            raise ValueError('nonincreasing command stamp')
        commands.append(stamp)
        if vx or vy or wz:
            if start is None:
                start = stamp
            last_motion = stamp
    if start is None:
        raise ValueError('no motion commands')
    diagnostics = []
    for stamp, compute in rows(directory, 'diagnostics', 'stamp_s', 'compute_ms'):
        if number(compute) < 0:
            raise ValueError('negative compute time')
        diagnostics.append(number(stamp))
    execution = []
    peaks = []
    moving = False
    wheels = [f'wheel_rad_s_{wheel}' for wheel in ('fl', 'fr', 'rl', 'rr')]
    for row in rows(directory, 'execution', 'chassis_stamp_s', 'fault', *wheels):
        stamp, fault, *speeds = map(number, row)
        execution.append(stamp)
        peaks.append(max(map(abs, speeds)))
        if peaks[-1] >= 0.05:
            moving = True
            start = min(start, stamp)
        if moving and fault:
            raise ValueError('chassis fault after motion')
    odometry = []
    for row in rows(directory, 'wheel_odometry', 'stamp_s', 'x_m', 'y_m', 'yaw_rad'):
        stamp, _, _, _ = map(number, row)
        odometry.append(stamp)
    odometry.sort()
    truth = []
    max_age = max_odom_age = 0.0
    matched = stopped = 0
    fields = ('sim_time_s', 'chassis_stamp_s', 'feedback_stamp_s', 'odom_time_s')
    for row in rows(directory, 'trajectory', *fields):
        stamp = number(row[0])
        if row[1]:
            index = bisect_right(execution, stamp) - 1
            if index < 0 or execution[index] != number(row[1]):
                raise ValueError('incorrect chassis predecessor')
            matched += 1
            stopped += peaks[index] < 0.05
        if stamp < start:
            continue
        truth.append(stamp)
        for source in row[1:3]:
            age = stamp - number(source)
            if age < -EPSILON or age > MAX_AGE + EPSILON:
                raise ValueError(f'invalid chassis or feedback age {age:.6f} s at {stamp}')
            max_age = max(max_age, age)
        index = bisect_right(odometry, stamp) - 1
        if index < 0 or odometry[index] != number(row[3]):
            raise ValueError('incorrect odometry predecessor')
        age = stamp - odometry[index]
        if age > MAX_AGE + EPSILON:
            raise ValueError(f'stale odometry at {stamp}')
        max_odom_age = max(max_odom_age, age)
    if len(truth) < 2 or not matched:
        raise ValueError('insufficient truth during motion')
    end = max(truth[-1], commands[-1], diagnostics[-1] if diagnostics else start)
    control_end = end
    if cancel_requested is not None:
        # Once the action is canceled Nav2 can stop publishing. Continue
        # checking the plant until a fresh stopped-wheel measurement arrives.
        requested = number(cancel_requested)
        if not start < requested <= execution[-1] or not moving:
            raise ValueError('cancellation outside measured motion')
        if commands[-1] < requested or last_motion == commands[-1] or peaks[-1] >= 0.05:
            raise ValueError('missing cancel stop command or stopped wheels')
        control_end = requested
        end = max(end, execution[-1])
    result = {
        'motion_max_age_s': max_age, 'motion_max_odom_age_s': max_odom_age,
        'stopped_fraction': stopped / matched,
    }
    streams = {
        'commands': commands, 'diagnostics': diagnostics, 'execution': execution,
        'truth': truth, 'odometry': odometry,
    }
    for name, stamps in streams.items():
        until = control_end if name in ('commands', 'diagnostics') else end
        if any(a > b for a, b in zip(stamps, stamps[1:])):
            raise ValueError(f'nonmonotonic {name} stamps')
        active = [t for t in stamps if start <= t <= until]
        if len(active) < 2:
            raise ValueError(f'insufficient {name} during motion')
        times = [start, *active, until]
        gap = max(b - a for a, b in zip(times, times[1:]))
        if gap > MAX_GAP + EPSILON:
            raise ValueError(f'{name} gap {gap:.6f} s during motion')
        result[name + '_samples'] = len(active)
        result[name + '_max_gap_s'] = gap
    return result
