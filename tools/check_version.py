#!/usr/bin/env python3
# Copyright 2026 zz990099
# SPDX-License-Identifier: Apache-2.0

"""Verify that both package manifests and CMake projects agree on a version."""

import argparse
from pathlib import Path
import re
import sys
from xml.etree import ElementTree

VERSION = re.compile(r'(?:0|[1-9][0-9]*)(?:\.(?:0|[1-9][0-9]*)){2}')
PACKAGES = ('swerve_mppi_core', 'swerve_mppi_ros')


def read_versions(root):
    """Read project versions and reject missing or invalid values."""
    versions = {}
    for package in PACKAGES:
        directory = root / package
        manifest = directory / 'package.xml'
        cmake = directory / 'CMakeLists.txt'
        versions[str(manifest.relative_to(root))] = ElementTree.parse(manifest).findtext('version')
        pattern = rf'^\s*project\s*\(\s*{package}\s+VERSION\s+([^\s)]+)'
        match = re.search(pattern, cmake.read_text(), flags=re.MULTILINE | re.IGNORECASE)
        versions[str(cmake.relative_to(root))] = match.group(1) if match else None
    invalid = [path for path, version in versions.items() if not VERSION.fullmatch(version or '')]
    if invalid:
        raise ValueError(f'Missing or invalid project version in {", ".join(invalid)}')
    return versions


def main():
    """Compare all version declarations and an optional release tag."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tag', help='Annotated release tag name, such as v1.0.0')
    args = parser.parse_args()
    try:
        versions = read_versions(Path(__file__).resolve().parents[1])
        distinct = set(versions.values())
        if len(distinct) != 1:
            raise ValueError(f'Package and CMake versions disagree: {versions}')
        version = distinct.pop()
        if args.tag is not None and args.tag != f'v{version}':
            raise ValueError(f'Tag {args.tag!r} must be v{version}')
    except (OSError, ElementTree.ParseError, ValueError) as exc:
        print(exc, file=sys.stderr)
        return 1
    print(f'Consistent project version: {version}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
