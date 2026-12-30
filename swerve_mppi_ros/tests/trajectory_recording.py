# Copyright 2026 zz990099
# SPDX-License-Identifier: Apache-2.0

"""Stream real observations to CSV; retain partial recordings on a failed case."""

from bisect import bisect_right
from collections import deque
import csv
import json
import math
from pathlib import Path
import time

from recording_coverage import coverage
from tracking_quality import evaluate
from tracking_quality import reference_match
from trajectory_scenarios import TITLES

DIAGNOSTICS = (
    'compute_ms',
    'lock_wait_ms',
    'prepare_ms',
    'costmap_ms',
    'optimize_ms',
    'retime_ms',
    'to_report_ms',
    'cost',
    'evaluated',
    'effective_samples',
    'invalid_state',
    'invalid_input',
    'invalid_control',
    'actuator_residual',
    'generator_error',
    'critic_rejected',
    'collision_rejected',
    'critic_errors',
    'controller_errors',
    'braking_selected',
    'presteering',
    'reference_speed',
    'geometric_heading',
    'geometric_heading_strength',
    'noise_scale',
    'reorientation_active',
    'reference_limit',
    'branch_distance',
    'branch_phase',
    'completed_transition',
    'route_section',
    'route_rotating',
    'remaining_path_m',
) + tuple(
    f'{candidate}_{field}'
    for candidate in ('mean', 'fresh', 'brake', 'slow', 'recovery', 'selected')
    for field in (
        'valid',
        'cost',
        'path',
        'heading',
        'velocity',
        'alignment',
        'effort',
        'progress',
        'goal',
    )
)


def heading(pose):
    q = pose.orientation
    return math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z)


def local_pose(pose, origin):
    angle = heading(origin)
    dx, dy = pose.position.x - origin.position.x, pose.position.y - origin.position.y
    return (
        math.cos(angle) * dx + math.sin(angle) * dy,
        -math.sin(angle) * dx + math.cos(angle) * dy,
        math.remainder(heading(pose) - angle, 2 * math.pi),
    )


def local_origin(pose):
    return {'x': pose.position.x, 'y': pose.position.y, 'yaw': heading(pose)}


def stamp(message):
    s = message.header.stamp
    return s.sec + s.nanosec * 1e-9


def path_error(x, y, points):
    errors = []
    for (ax, ay, _), (bx, by, _) in zip(points, points[1:]):
        dx, dy = bx - ax, by - ay
        u = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / max(1e-12, dx * dx + dy * dy)))
        errors.append(math.hypot(x - ax - u * dx, y - ay - u * dy))
    return min(errors) if errors else math.hypot(x - points[0][0], y - points[0][1])


class Recording:
    def __init__(self, directory, name, points, seed, odom_origin, truth_origin, initial_stamp):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.points = points
        self.odom_origin, self.truth_origin = odom_origin, truth_origin
        self.last_stamp = initial_stamp - 1e-9
        self.start = time.monotonic()
        self.errors = []
        self.last_pose = None
        self.heading_errors = []
        self.last_request = None
        self.last_publication = None
        self.nonincreasing_command_stamps = 0
        self.restamped_stops = 0
        self.chassis_faults_after_motion = 0
        self.execution_motion_started = False
        self.previous_fault = 0
        self.max_feedback_linear_rate = 0.0
        self.max_feedback_angular_rate = 0.0
        self.effective_samples = []
        self.max_request_linear_rate = 0.0
        self.max_request_angular_rate = 0.0
        self.stopped = 0
        self.chassis_history = []
        self.odom_history = []
        self.pending = deque()
        self.unmatched = 0
        self.max_chassis_age = 0.0
        self.moving_started = None
        self.first_stamp = None
        self.tracking_samples = 0
        self.tracking_stopped = 0
        self.execution_previous = None
        self.execution_seconds = [0.0] * 5
        self.metadata = {
            'recording_version': 2,
            'scenario': name,
            'title': TITLES.get(name, name),
            'seed': seed,
            'reference': points,
            'source': 'Independent Gazebo ground truth',
            'coordinate_frame': 'initial_body',
            'status': 'running',
            'origins': {'odom': local_origin(odom_origin), 'truth': local_origin(truth_origin)},
        }
        self.file = (self.directory / 'trajectory.csv').open('w', newline='', buffering=1)
        self.writer = csv.writer(self.file)
        self.writer.writerow(
            [
                'sim_time_s',
                'wall_elapsed_s',
                'truth_x_m',
                'truth_y_m',
                'truth_yaw_rad',
                'odom_time_s',
                'odom_x_m',
                'odom_y_m',
                'odom_yaw_rad',
                'path_error_m',
                'peak_wheel_rad_s',
                'requested_vx_m_s',
                'requested_vy_m_s',
                'requested_wz_rad_s',
                'chassis_stamp_s',
                'feedback_stamp_s',
                'command_stamp_s',
                'execution',
                'fault',
                'generator_valid',
            ]
            + [
                f'{field}_{wheel}'
                for field in (
                    'steering_rad',
                    'wheel_rad_s',
                    'target_steering_rad',
                    'target_wheel_rad_s',
                )
                for wheel in ('fl', 'fr', 'rl', 'rr')
            ]
        )
        self.tf_file = (self.directory / 'map_to_odom.csv').open('w', newline='', buffering=1)
        self.tf_writer = csv.writer(self.tf_file)
        self.tf_writer.writerow(['stamp_s', 'x_m', 'y_m', 'yaw_rad'])
        self.wheel_odom_file = (self.directory / 'wheel_odometry.csv').open(
            'w', newline='', buffering=1
        )
        self.wheel_odom_writer = csv.writer(self.wheel_odom_file)
        self.wheel_odom_writer.writerow(['stamp_s', 'x_m', 'y_m', 'yaw_rad'])
        self.prediction_file = (self.directory / 'predictions.csv').open(
            'w', newline='', buffering=1
        )
        self.command_file = (self.directory / 'commands.csv').open('w', newline='', buffering=1)
        self.command_writer = csv.writer(self.command_file)
        self.command_writer.writerow(
            [
                'command_stamp_s',
                'observer_stamp_s',
                'vx_m_s',
                'vy_m_s',
                'wz_rad_s',
                'restamped_stop',
            ]
        )
        self.execution_file = (self.directory / 'execution.csv').open('w', newline='', buffering=1)
        self.execution_writer = csv.writer(self.execution_file)
        self.execution_writer.writerow(
            [
                'chassis_stamp_s',
                'feedback_stamp_s',
                'command_stamp_s',
                'command_sequence',
                'execution',
                'fault',
                'generator_valid',
            ]
            + [
                f'{field}_{wheel}'
                for field in (
                    'steering_rad',
                    'wheel_rad_s',
                    'target_steering_rad',
                    'target_wheel_rad_s',
                )
                for wheel in ('fl', 'fr', 'rl', 'rr')
            ]
        )
        self.prediction_writer = csv.writer(self.prediction_file)
        self.prediction_writer.writerow(
            ['prediction_stamp_s', 'horizon_step', 'x_m', 'y_m', 'yaw_rad']
        )
        self.diagnostic_file = (self.directory / 'diagnostics.csv').open(
            'w', newline='', buffering=1
        )
        self.diagnostic_writer = csv.writer(self.diagnostic_file)
        self.diagnostic_writer.writerow(['stamp_s'] + list(DIAGNOSTICS))
        self._write_metadata()

    def transforms(self, message):
        for item in message.transforms:
            if item.header.frame_id != 'map' or item.child_frame_id != 'odom':
                continue
            q = item.transform.rotation
            angle = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self.tf_writer.writerow(
                [stamp(item), item.transform.translation.x, item.transform.translation.y, angle]
            )

    def wheel_odometry(self, message):
        pose = message.pose.pose
        self.wheel_odom_writer.writerow(
            [stamp(message), pose.position.x, pose.position.y, heading(pose)]
        )
        timestamp = stamp(message)
        index = bisect_right(self.odom_history, timestamp, key=lambda item: item[0])
        self.odom_history.insert(index, (timestamp, *local_pose(pose, self.odom_origin)))
        self._flush_observations()
        del self.odom_history[:-512]

    def diagnostic(self, message):
        for status in message.status:
            values = {item.key: item.value for item in status.values}
            if 'compute_ms' not in values:
                continue
            self.diagnostic_writer.writerow(
                [stamp(message)] + [values.get(key, '') for key in DIAGNOSTICS]
            )
            if 'effective_samples' in values:
                self.effective_samples.append(float(values['effective_samples']))

    def command(self, message, observer_stamp):
        source = message.header.stamp
        timestamp_ns = source.sec * 1_000_000_000 + source.nanosec
        request = (message.twist.linear.x, message.twist.linear.y, message.twist.angular.z)
        restamped_stop = False
        if self.last_publication is not None:
            previous_ns, previous, previous_restamped = self.last_publication
            delta_ns = timestamp_ns - previous_ns
            if delta_ns <= 0:
                self.nonincreasing_command_stamps += 1
                self.command_writer.writerow([stamp(message), observer_stamp, *request, 0])
                return
            # The relay emits a same-tick zero 1 us after the preceding motion stamp.
            restamped_stop = delta_ns == 1_000 and not any(request) and any(previous)
            if not (restamped_stop or previous_restamped):
                dt = delta_ns * 1e-9
                self.max_request_linear_rate = max(
                    self.max_request_linear_rate,
                    math.hypot(request[0] - previous[0], request[1] - previous[1]) / dt,
                )
                self.max_request_angular_rate = max(
                    self.max_request_angular_rate, abs(request[2] - previous[2]) / dt
                )
        self.command_writer.writerow(
            [stamp(message), observer_stamp, *request, int(restamped_stop)]
        )
        self.restamped_stops += restamped_stop
        self.last_publication = (timestamp_ns, request, restamped_stop)

    def execution(self, message):
        timestamp = stamp(message)
        if self.execution_previous is not None:
            previous, phase = self.execution_previous
            dt = timestamp - previous
            if 0 < dt <= 0.1 and 0 <= phase < 5:
                self.execution_seconds[phase] += dt
        self.execution_previous = (timestamp, message.execution)
        self.execution_motion_started |= max(map(abs, message.wheel_speeds)) >= 0.05
        if (
            self.execution_motion_started
            and message.fault
            and message.fault != self.previous_fault
        ):
            self.chassis_faults_after_motion += 1
        self.previous_fault = message.fault
        row = (
            [
                stamp(message),
                message.feedback_stamp.sec + message.feedback_stamp.nanosec * 1e-9,
                message.command_stamp.sec + message.command_stamp.nanosec * 1e-9,
                message.command_sequence,
                message.execution,
                message.fault,
                int(message.generator_valid),
            ]
            + list(message.steering_angles)
            + list(message.wheel_speeds)
            + list(message.target_steering)
            + list(message.target_wheel_speeds)
        )
        self.execution_writer.writerow(row)
        # Store scalar snapshots. Callback arrival order across topics is arbitrary.
        velocity = message.requested_velocity
        request = (velocity.linear.x, velocity.linear.y, velocity.angular.z)
        peak = max(map(abs, message.wheel_speeds))
        index = bisect_right(self.chassis_history, timestamp, key=lambda item: item[0])
        self.chassis_history.insert(index, (timestamp, peak, request, row))
        self._flush_observations()
        del self.chassis_history[:-512]

    def prediction(self, message):
        for i, item in enumerate(message.poses):
            x, y, angle = local_pose(item.pose, self.odom_origin)
            self.prediction_writer.writerow([stamp(message), i, x, y, angle])

    def _write_metadata(self):
        temporary = self.directory / 'result.tmp'
        temporary.write_text(json.dumps(self.metadata, indent=2) + '\n')
        temporary.replace(self.directory / 'result.json')

    def observe(self, history):
        for observation in history:
            timestamp = stamp(observation)
            if timestamp <= self.last_stamp:
                continue
            self.last_stamp = timestamp
            self.last_pose = local_pose(observation.pose.pose, self.truth_origin)
            x, y, a = self.last_pose
            error = path_error(x, y, self.points)
            self.errors.append(error)
            _, reference_yaw = reference_match(x, y, self.points)
            self.heading_errors.append(abs(math.remainder(a - reference_yaw, 2 * math.pi)))
            self.pending.append([
                timestamp, time.monotonic() - self.start, x, y, a, error
            ])
            self._flush_observations()

    def _flush_observations(self, closing=False):
        # Wait for both streams, bounding the backlog if either stops.
        history = self.chassis_history
        odometry = self.odom_history
        while self.pending:
            timestamp = self.pending[0][0]
            if not closing and len(self.pending) < 64 and (
                not history or history[-1][0] < timestamp
                or not odometry or odometry[-1][0] < timestamp
            ):
                break
            observation = self.pending.popleft()
            wheel = bisect_right(odometry, timestamp, key=lambda item: item[0]) - 1
            observation[5:5] = odometry[wheel] if wheel >= 0 else [None] * 4
            index = bisect_right(history, timestamp, key=lambda item: item[0]) - 1
            if self.first_stamp is None:
                self.first_stamp = timestamp
            if index < 0:
                self.unmatched += 1
                self.writer.writerow(observation + [None] * 26)
                continue
            source, peak, request, row = history[index]
            self.max_chassis_age = max(self.max_chassis_age, timestamp - source)
            if peak >= 0.05 and self.moving_started is None:
                self.moving_started = timestamp
            if self.moving_started is not None:
                self.tracking_samples += 1
                self.tracking_stopped += peak < 0.05
            self.stopped += peak < 0.05
            command_time, fault = row[2], row[5]
            if self.last_request is not None:
                previous_time, previous, previous_fault = self.last_request
                dt = command_time - previous_time
                if dt > 1e-6 and not previous_fault and not fault:
                    self.max_feedback_linear_rate = max(
                        self.max_feedback_linear_rate,
                        math.hypot(request[0] - previous[0], request[1] - previous[1]) / dt,
                    )
                    self.max_feedback_angular_rate = max(
                        self.max_feedback_angular_rate, abs(request[2] - previous[2]) / dt
                    )
            self.last_request = (command_time, request, fault)
            # trajectory.csv omits the execution stream's command_sequence column.
            self.writer.writerow(observation + [peak, *request, *row[:3], *row[4:]])

    def close(self, success, reason, compute_times):
        self._flush_observations(closing=True)
        self.tf_file.close()
        self.wheel_odom_file.close()
        self.file.close()
        self.prediction_file.close()
        self.command_file.close()
        self.execution_file.close()
        self.diagnostic_file.close()
        count = len(self.errors)
        self.metadata.update(
            status='passed' if success else 'failed',
            reason=reason,
            samples=count,
            unmatched_chassis_samples=self.unmatched,
            max_chassis_age_s=self.max_chassis_age,
            wall_duration_s=time.monotonic() - self.start,
            nonincreasing_command_stamps=self.nonincreasing_command_stamps,
            restamped_stops=self.restamped_stops,
            chassis_faults_after_motion=self.chassis_faults_after_motion,
        )
        self.metadata['initial_wait_to_motion_s'] = (
            self.moving_started - self.first_stamp
            if self.moving_started is not None and self.first_stamp is not None
            else None
        )
        self.metadata['execution_duration_s'] = dict(
            zip(
                ('tracking', 'limited', 'braking', 'presteering', 'stopped'),
                self.execution_seconds,
            )
        )
        self.metadata['tracking_stopped_fraction'] = (
            self.tracking_stopped / self.tracking_samples if self.tracking_samples else None
        )
        matched = count - self.unmatched
        if count:
            gx, gy, ga = self.points[-1]
            x, y, a = self.last_pose
            self.metadata.update(
                path_rms_m=math.sqrt(sum(v * v for v in self.errors) / count),
                path_peak_m=max(self.errors),
                stopped_fraction=self.stopped / matched if matched else None,
                final_position_error_m=math.hypot(x - gx, y - gy),
                final_yaw_error_rad=abs(math.remainder(a - ga, 2 * math.pi)),
                heading_rms_rad=math.sqrt(sum(v * v for v in self.heading_errors) / count),
                heading_peak_rad=max(self.heading_errors),
                max_request_linear_rate=self.max_request_linear_rate,
                max_request_angular_rate=self.max_request_angular_rate,
                max_feedback_linear_rate=self.max_feedback_linear_rate,
                max_feedback_angular_rate=self.max_feedback_angular_rate,
            )
        if compute_times:
            ordered = sorted(compute_times)
            self.metadata['compute_ms'] = {
                str(p): ordered[min(len(ordered) - 1, int(len(ordered) * p / 100))]
                for p in (50, 95, 99)
            }
        if compute_times:
            self.metadata['compute_p99_ms'] = self.metadata['compute_ms']['99']
        if self.effective_samples:
            self.metadata['effective_samples_mean'] = sum(self.effective_samples) / len(
                self.effective_samples
            )
            self.metadata['effective_samples_min'] = min(self.effective_samples)
        self.metadata['goal_success'] = success
        limits, failures, warnings = evaluate(self.metadata)
        try:
            self.metadata['coverage'] = coverage(
                self.directory, self.metadata['origins']['odom'],
                self.metadata.get('cancel_requested_s'),
            )
        except (OSError, ValueError, csv.Error) as error:
            failures.append(f'recording coverage: {error}')
        self.metadata.update(
            quality_limits=limits, quality_failures=failures, quality_warnings=warnings
        )
        if failures:
            self.metadata['status'] = 'failed'
        self._write_metadata()
