# Versions and releasing

The core and ROS packages share one SemVer version and a corresponding
`vMAJOR.MINOR.PATCH` Git tag. Compatible fixes increment the patch. Additive
public capabilities increment the minor. Changes that break a supported
contract increment the major. The current CMake package version file specifies
`SameMinorVersion`, so an explicit CMake request for a different minor may
require updating the consumer's dependency version.

## Public contracts

- Installed C++ core headers under `include/swerve_mppi/` and the
  `swerve_mppi::core` CMake target.
- Nav2 plugin identifiers `swerve_mppi_ros::Nav2Controller` and
  `swerve_mppi_ros::OrderedGoalChecker`, and their documented parameters.
- The stamped body velocity and chassis-state contract described in
  [Nav2 integration](ROS.md).

## Release candidate checklist

1. Land the release preparation PR and select the resulting `main` commit.
2. Verify the required CI and the amd64 32-case and 100 m workflows on the
   same commit. CI starts both benchmarks when the release validation workflow
   changes. For a later candidate that leaves simulation inputs unchanged,
   use the benchmarks' manual dispatch. Retain the environment, trajectory
   and result files and confirm the native arm64 FollowPath smoke.
3. Validate the install guide and documentation build. Confirm that
   `python3 tools/check_version.py --tag v1.0.0` succeeds for the first release.
4. Update the [changelog](https://github.com/zz990099/swerve_mppi/blob/main/CHANGELOG.md)
   and associate the CI run links with the release. After maintainer approval,
   tag the verified commit and publish its GitHub source release. The tag
   workflow verifies package versions on the tagged source.

Publishing ROS binary packages through Bloom and rosdistro also requires the
chassis dependencies to be resolvable from a clean Jazzy build farm workspace.
