# Changelog

## v1.0.0 · release candidate

- Introduce the continuous four-wheel swerve MPPI controller for ROS 2 Jazzy and
  Nav2 FollowPath.
- Retain the final path pose yaw and use a soft geometric heading preference
  during travel. Add an ordered goal checker and a stamped velocity guard.
- Export a standalone C++17 core and lock the compatible chassis revision.
- Document the Gazebo Harmonic demo and the 32-scenario and 100 m validation
  suites.

The continuous command and ROS integration supersede the earlier motion-mode
request and acknowledgement interfaces. See the [migration guide](docs/migration.md)
for the command, configuration, and wheel-speed unit changes.
