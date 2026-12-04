# Architecture and interfaces

`swerve_mppi_core` is the ROS-free optimizer, wheel execution model, and
tracking critic library. It uses the chassis core geometry and actuator model
from the revision in `dependencies.repos`.

`swerve_mppi_ros` loads the Nav2 controller and ordered goal checker. It binds
the controller to the Nav2 path, costmap, TF, and live chassis observations,
and returns body velocity. See [ROS integration](ROS.md) for the topic and frame
contract and the [full architecture notes](https://github.com/zz990099/swerve_mppi/blob/main/ARCHITECTURE.md)
for prediction, warm start, clearance, and stop behavior.
