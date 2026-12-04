# Configuration reference

The bundled [controller YAML](https://github.com/zz990099/swerve_mppi/blob/main/swerve_mppi_ros/config/controller.yaml)
configures the `controller_server`, its goal checker, its controller plugin, and
the demo costmap. Plugin parameters are namespaced under the configured plugin
ID, normally `FollowPath` or `goal_checker`. Update them before configuring the
lifecycle node. Use Nav2's speed-limit input for runtime planner caps.

## FollowPath

| Parameter | Value in the bundled setup | Units and constraints |
| --- | --- | --- |
| `horizon`, `samples`, `iterations` | 24, 24, 1 | Positive integer counts. The optimizer validates the supported sizes. |
| `model_dt`, `integration_dt` | 0.1, 0.01 | Seconds. The integration step is positive and no larger than the model step. |
| `steering_time_constant` | 0.10 | Seconds. Prediction uses the first-order steering response. |
| `max_speed`, `max_yaw_rate` | 0.8, 0.8 | m/s and rad/s. Planner caps must respect the chassis limits. |
| `state_topic` | `chassis_controller/state` | Relative to the controller namespace. |
| `state_timeout`, `state_future_tolerance` | 0.25, 0.03 | Seconds. Timeout is positive. The future allowance is nonnegative and is 0.01 s by default when omitted from the YAML. |
| `transform_tolerance` | 0.1 | Seconds. Nonnegative TF lookup timeout. |
| `geometric_heading_weight`, `geometric_heading_scale` | 0.4, 0.35 | Cost weight and radians. Zero weight disables the heading preference. |
| `geometric_heading_window`, `geometric_heading_turn_scale` | 1.0, 0.6 | Arc length in metres and cumulative turn scale in radians. |
| `geometric_heading_allow_reverse` | false | Boolean. Enables the reverse geometric heading preference. |
| `longitudinal_jerk_weight` | 0.12 | Cost weight. Zero disables the term. |
| `use_costmap`, `unknown_is_obstacle` | true, true | Booleans. Enable the collision critic and choose how it treats unknown cells. |
| `seed` | 42 | Integer pseudo-random seed. |

Geometry, drive and steering limit parameters must match the chassis.
See [the physical contract](ROS.md#physical-contract-and-tuning) for names,
units, and behavior. The core
[configuration defaults](https://github.com/zz990099/swerve_mppi/blob/main/swerve_mppi_core/include/swerve_mppi/config.hpp)
and
[tracking weights](https://github.com/zz990099/swerve_mppi/blob/main/swerve_mppi_core/include/swerve_mppi/critic.hpp)
define additional settings.

## Goal checker

| Parameter | Bundled value | Units |
| --- | --- | --- |
| `xy_goal_tolerance` | 0.05 | m |
| `yaw_goal_tolerance` | 0.0872664626 | rad |
| `trans_stopped_velocity` | 0.035 | m/s |
| `rot_stopped_velocity` | 0.035 | rad/s |
| `settle_time` | 0.3 | s |
| `state_future_tolerance` | 0.03 | s |

The checker also requires healthy actuator feedback and stopped wheels. See
[Nav2 integration](ROS.md) for the relationship between the goal checker, the
controller, and the chassis.

## Simulation frames

The bundled local costmap uses `odom` with robot frame `base_footprint`.
Map-frame physical tests use the plant's wheel odometry and an ideal
Gazebo-truth-derived `map → odom` transform. See [map-frame validation](MAP_FRAME_VALIDATION.md).
For navigation with obstacles, use the actual localization and costmap sources
for the robot.
