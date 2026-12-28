#!/usr/bin/env python3
# Copyright 2026 zz990099
# SPDX-License-Identifier: Apache-2.0

"""Print the simulator run environment as a JSON object."""

import argparse
import json
import os
import platform
import subprocess


def main():
    """Collect the checked-out revisions and installed simulator dependencies."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('chassis_root')
    args = parser.parse_args()
    packages = subprocess.check_output(
        [
            'dpkg-query',
            '-W',
            '-f=${binary:Package}\t${Version}\n',
            'ros-jazzy-rmw-*',
            'ros-jazzy-cyclonedds*',
            'ros-jazzy-nav2-*',
            'ros-jazzy-gz-*-vendor',
            'ros-jazzy-ros-gz*',
            'ros-jazzy-gz-ros2-control',
            'cmake',
            'gcc',
            'python3',
        ],
        text=True,
    ).splitlines()
    data = {
        'mppi_sha': subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True).strip(),
        'chassis_sha': subprocess.check_output(
            ['git', '-C', args.chassis_root, 'rev-parse', 'HEAD'],
            text=True,
        ).strip(),
        'pr_head_sha': os.environ.get('PR_HEAD') or None,
        'architecture': platform.machine(),
        'ros_distro': os.environ.get('ROS_DISTRO', 'jazzy'),
        'rmw_implementation': os.environ.get('RMW_IMPLEMENTATION'),
        'discovery_range': os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE'),
        'packages': dict(line.split('\t', 1) for line in packages),
    }
    print(json.dumps(data, indent=2, sort_keys=True))


if __name__ == '__main__':
    main()
