#!/usr/bin/env python3
# Copyright 2026 zz990099
# SPDX-License-Identifier: Apache-2.0

"""Check or apply C++ formatting with the default Jazzy ament configuration."""

import argparse
import os
from pathlib import Path
import subprocess
import sys


def main():
    """Run the formatter and check the resulting files."""
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--check', action='store_true', help='Check formatting (default)')
    mode.add_argument('--fix', action='store_true', help='Apply the Jazzy formatting rules')
    args = parser.parse_args()
    if os.environ.get('ROS_DISTRO') != 'jazzy':
        print('Source /opt/ros/jazzy/setup.bash before running this command.', file=sys.stderr)
        return 2
    root = Path(__file__).resolve().parents[1]
    packages = ['swerve_mppi_core', 'swerve_mppi_ros']
    if args.fix:
        # The ament wrapper reports changes as divergence even when it fixes them.
        subprocess.run(['ament_uncrustify', '--reformat', *packages], cwd=root, check=False)
    return subprocess.run(['ament_uncrustify', *packages], cwd=root, check=False).returncode


if __name__ == '__main__':
    sys.exit(main())
