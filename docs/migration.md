# Migration to the continuous controller

- Configure `swerve_mppi_ros::Nav2Controller` and
  `swerve_mppi_ros::OrderedGoalChecker` in Jazzy Nav2. Use the included
  launch and [configuration guide](configuration.md) as the starting point.
- The command interface is stamped continuous body velocity with `vx`, `vy`,
  and `wz`. Remove integrations for the old standalone bridge, motion mode
  requests, and motion-mode acknowledgements.
- Wheel joint speed and acceleration use rad/s and rad/s². Match the chassis'
  geometry and actuator limits, and convert any old wheel-rim speed inputs
  before building an execution snapshot.
- Intermediate pose yaw can be left as path metadata. The controller optimizes
  body heading using the geometry of the path and retains the final pose yaw
  for goal correction.

See the [Nav2 and chassis contract](ROS.md) for details about clocks,
transforms, feedback, and the velocity chain.
