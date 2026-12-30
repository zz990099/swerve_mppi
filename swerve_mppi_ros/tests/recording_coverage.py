# Copyright 2026 zz990099
# SPDX-License-Identifier: Apache-2.0

"""Check persisted streams in simulation time, including both ends of motion."""

from bisect import bisect_right
import csv
import math

MAX_AGE = 0.05
MAX_GAP = 0.25
STOP_GAP = 0.10  # Two 20 Hz cycles, including cancellation dispatch.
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


def check_braking(requested, requests, execution, feedback, accepted, peaks):
    zeros = [t for t, velocity in requests.items() if t >= requested and not any(velocity)]
    if not zeros or zeros[0] - requested > STOP_GAP + EPSILON:
        raise ValueError('missing or delayed cancel stop command')
    if any(any(v) for t, v in requests.items() if t > zeros[0]):
        raise ValueError('motion resumed after cancel stop command')
    moving = [i for i, peak in enumerate(peaks) if peak >= 0.05]
    if not moving or feedback[moving[0]] >= requested or moving[-1] == len(peaks) - 1:
        raise ValueError('missing measured motion or standstill')
    # A zero must actually reach the chassis. Require fresh feedback after
    # that handoff and after the last moving sample, even on a quiet tail.
    handoff = next((i for i, t in enumerate(accepted) if t >= zeros[0]), None)
    if handoff is None or execution[handoff] - zeros[0] > STOP_GAP + EPSILON:
        raise ValueError('missing or delayed accepted stop')
    stop = next((
        i for i in range(max(moving[-1] + 1, handoff), len(peaks))
        if feedback[i] >= max(accepted[handoff], execution[handoff])
        and feedback[i] > requested and -EPSILON <= execution[i] - feedback[i] <= MAX_AGE + EPSILON
    ), None)
    if stop is None:
        raise ValueError('missing fresh stopped wheels after accepted stop')
    until = execution[stop]
    for stamps in (zeros, accepted[handoff:]):
        times = [zeros[0], *(t for t in stamps if t <= until), until]
        if any(b - a > STOP_GAP + EPSILON for a, b in zip(times, times[1:])):
            raise ValueError('cancel stop command gap before standstill')


def check_pose(raw, origin, recorded):
    x, y, yaw = raw
    dx, dy = x - origin['x'], y - origin['y']
    angle = origin['yaw']
    c, s = math.cos(angle), math.sin(angle)
    expected = (c * dx + s * dy, -s * dx + c * dy, math.remainder(yaw - angle, math.tau))
    if not all(math.isclose(number(v), e, abs_tol=EPSILON) for v, e in zip(recorded, expected)):
        raise ValueError('trajectory disagrees with wheel odometry')


def coverage(directory, origin, cancel_requested=None):
    commands = []
    start = None
    requests = {}
    for row in rows(directory, 'commands', 'command_stamp_s', 'vx_m_s', 'vy_m_s', 'wz_rad_s'):
        stamp, vx, vy, wz = map(number, row)
        if commands and stamp <= commands[-1]:
            raise ValueError('nonincreasing command stamp')
        commands.append(stamp)
        requests[stamp] = (vx, vy, wz)
        if vx or vy or wz:
            if start is None:
                start = stamp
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
    feedback, accepted, sequences = [], [], []
    for row in rows(
        directory, 'execution', 'chassis_stamp_s', 'feedback_stamp_s', 'command_stamp_s',
        'command_sequence', 'fault', *wheels,
    ):
        stamp, source, command = map(number, row[:3])
        sequence = int(row[3])
        fault, *speeds = map(number, row[4:])
        if sequences and (
            sequence < sequences[-1] or command < accepted[-1]
            or (sequence == sequences[-1]) != (command == accepted[-1])
        ):
            raise ValueError('inconsistent accepted command sequence')
        if command >= commands[0] and command not in requests:
            raise ValueError('accepted command missing from publication stream')
        sequences.append(sequence)
        accepted.append(command)
        feedback.append(source)
        execution.append(stamp)
        peaks.append(max(map(abs, speeds)))
        if peaks[-1] >= 0.05:
            moving = True
            start = min(start, stamp)
        if moving and fault:
            raise ValueError('chassis fault after motion')
    poses = {}
    for row in rows(directory, 'wheel_odometry', 'stamp_s', 'x_m', 'y_m', 'yaw_rad'):
        stamp, *pose = map(number, row)
        poses[stamp] = pose
    odometry = sorted(poses)
    truth = []
    max_age = max_odom_age = 0.0
    matched = stopped = 0
    fields = (
        'sim_time_s', 'chassis_stamp_s', 'feedback_stamp_s', 'odom_time_s',
        'odom_x_m', 'odom_y_m', 'odom_yaw_rad', 'command_stamp_s', 'peak_wheel_rad_s',
        'requested_vx_m_s', 'requested_vy_m_s', 'requested_wz_rad_s',
    )
    for row in rows(directory, 'trajectory', *fields):
        stamp = number(row[0])
        if row[1]:
            index = bisect_right(execution, stamp) - 1
            if index < 0 or execution[index] != number(row[1]):
                raise ValueError('incorrect chassis predecessor')
            command = accepted[index]
            if (
                feedback[index] != number(row[2]) or command != number(row[7])
                or peaks[index] != number(row[8])
                or (command in requests and tuple(map(number, row[9:])) != requests[command])
            ):
                raise ValueError('trajectory disagrees with execution or accepted request')
            matched += 1
            stopped += peaks[index] < 0.05
        wheel = bisect_right(odometry, stamp) - 1
        if wheel >= 0:
            if odometry[wheel] != number(row[3]):
                raise ValueError('incorrect odometry predecessor')
            check_pose(poses[odometry[wheel]], origin, row[4:7])
        if stamp < start:
            continue
        if not row[1] or wheel < 0:
            raise ValueError('missing active chassis or wheel odometry')
        truth.append(stamp)
        for source in (execution[index], feedback[index]):
            age = stamp - source
            if age < -EPSILON or age > MAX_AGE + EPSILON:
                raise ValueError(f'invalid chassis or feedback age {age:.6f} s at {stamp}')
            max_age = max(max_age, age)
        age = stamp - odometry[wheel]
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
        check_braking(requested, requests, execution, feedback, accepted, peaks)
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
