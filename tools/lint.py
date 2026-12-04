#!/usr/bin/env python3
"""Check repository sources with the Jazzy linters used by Nav2."""

import argparse
import os
from pathlib import Path
import subprocess
import sys


def main():
    """Run each source and workflow check without modifying files."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='Check repository sources (default)')
    parser.parse_args()
    if os.environ.get('ROS_DISTRO') != 'jazzy':
        print('Source /opt/ros/jazzy/setup.bash before running this command.', file=sys.stderr)
        return 2
    root = Path(__file__).resolve().parents[1]
    packages = ['swerve_mppi_core', 'swerve_mppi_ros']
    python_paths = ['swerve_mppi_ros', 'tools']
    # Keep this one rule deferred until the repository adopts a license and authorship headers.
    copyright_filter = [] if (root / 'LICENSE').is_file() else ['--filters=-legal/copyright']
    checks = [
        [sys.executable, 'tools/format.py', '--check'],
        ['ament_cpplint', *copyright_filter, *packages],
        ['ament_flake8', *python_paths],
        ['ament_pep257', *python_paths],
        ['ament_xmllint', *packages],
        ['ament_lint_cmake', *packages],
        ['yamllint', '.github', 'dependencies.repos', 'swerve_mppi_ros/config'],
        ['actionlint', '-shellcheck='],
    ]
    failed = []
    for command in checks:
        print(f'Running {command[0]} {command[1]}', flush=True)
        try:
            if subprocess.run(command, cwd=root, check=False).returncode:
                failed.append(command)
        except FileNotFoundError:
            print(f'Required tool is missing: {command[0]}', file=sys.stderr)
            failed.append(command)
    for command in failed:
        print(f'Failed: {" ".join(command)}', file=sys.stderr)
    return int(bool(failed))


if __name__ == '__main__':
    sys.exit(main())
