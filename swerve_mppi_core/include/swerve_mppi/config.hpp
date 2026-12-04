// Copyright 2026 zz990099
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <cstddef>
#include <cstdint>
#include <swerve_chassis_core/types.hpp>
namespace swerve_mppi
{
struct Config
{
  swerve_chassis_core::Geometry geometry;
  swerve_chassis_core::Limits limits;
  // Planner limits may be lower than physical limits (e.g. Nav2 speed limit).
  double max_speed = 0.8, max_yaw_rate = 0.8;
  double model_dt = 0.1, integration_dt = 0.01;
  double steering_time_constant = 0.10;  // Gazebo steering response, checked against recordings.
  std::size_t horizon = 24, samples = 24, iterations = 1;
  double noise_linear = 0.06, noise_angular = 0.08, noise_correlation = 0.8;
  double temperature = 0.5;
  double approach_distance = 0.5, approach_gain = 2.0;
  double max_residual = 0.08;
  double position_scale = .03, heading_scale = .05, cross_gain = 4.;
  double path_corridor = .04;
  // Path samples are geometric only. The final pose yaw contributes only after
  // measured ordered progress enters this terminal region.
  double goal_heading_activation_distance = .08;
  // Optional soft preference for the ordered geometric direction, independent
  // of waypoint yaw and terminal-heading precision. Zero weight also disables
  // the structured geometric-heading proposal.
  double geometric_heading_weight = .4, geometric_heading_scale = .35;
  double geometric_heading_window = 1.0, geometric_heading_turn_scale = .6;
  bool geometric_heading_allow_reverse = false;
  std::uint32_t seed = 42;
};
void validate(const Config & config);
}  // namespace swerve_mppi
