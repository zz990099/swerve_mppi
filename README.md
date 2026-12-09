# Swerve MPPI

A C++17 sampling controller for independent four-wheel steering and drive.
It predicts actuator execution with `swerve_chassis_core` and outputs continuous
body-frame velocity commands through Nav2 FollowPath.

| Component | Supported environment |
| --- | --- |
| Nav2 integration | ROS 2 Jazzy on Ubuntu 24.04 amd64 and arm64 |
| Simulation | Gazebo Harmonic. Full 32-case and 100 m benchmarks on amd64. FollowPath smoke test on arm64. |
| Core library | Standalone CMake and C++17 |

Start with the [installation guide](docs/install.md). It covers the pinned
chassis dependency, a clean Jazzy build, and the Gazebo demo. The
[documentation index](docs/index.md) links to controller configuration, Nav2
integration, migration, and reproducible tests.

The [Jazzy test image](docs/LOCAL_TEST_IMAGE.md) provides a prebuilt amd64 workspace
for running the Gazebo trajectory benchmarks locally.

[Apache-2.0](LICENSE) · [Contributing](CONTRIBUTING.md) ·
[CI results](https://github.com/zz990099/swerve_mppi/actions) ·
[Releases](https://github.com/zz990099/swerve_mppi/releases)
