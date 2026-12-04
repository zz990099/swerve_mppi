# Contributing to swerve_mppi

Open a short-lived branch from an up-to-date `main` and submit a pull request
against `main`. Keep each pull request focused on one change. Use a descriptive
PR title and identify any changes to the public C++ API, Nav2 plugin IDs, ROS
interfaces, or parameter defaults.

## Build and test

The supported ROS distribution is Jazzy. Use Ubuntu 24.04 with Gazebo Harmonic
for simulation. Follow the [installation instructions](README.md) to import the
chassis revision in `dependencies.repos` and build the packages.

- Run standalone CTest for changes to `swerve_mppi_core`.
- Run the ROS package tests for plugin, launch, and configuration changes.
- Use the [validation guide](docs/VALIDATION.md) to reproduce affected physical
  scenarios. Include the relevant Actions run or local commands and results.
- Use the formatting command listed in the validation guide before submitting
  C++ changes.

## Sign and submit

Use `git commit -s` with your name and email to add your
[Developer Certificate of Origin](https://developercertificate.org/) sign-off.
Keep attribution and sign-offs when carrying changes from other contributors.

Fill out the PR template and resolve review findings and failing checks. The
maintainer squash-merges approved changes. If a change must be reverted after
merge, open a PR that reverts the squash commit. Keep the review and test evidence
in the original PR.

Report potential vulnerabilities using the [security policy](SECURITY.md).
