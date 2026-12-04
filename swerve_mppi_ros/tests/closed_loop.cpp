// Copyright 2026 zz990099
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <iostream>
#include <stdexcept>

#include "swerve_mppi/controller.hpp"
#include "swerve_mppi_ros/control_support.hpp"
using swerve_mppi::Config;
using swerve_mppi::Controller;
using swerve_mppi::Input;
using swerve_mppi::PathView;
using swerve_mppi::Pose;
using swerve_mppi::State;
using swerve_mppi::Status;
using swerve_mppi::distance;
using swerve_mppi::wrap_angle;
namespace chassis = swerve_chassis_core;
int main()
{
  Config config;
  std::vector<std::vector<Pose>> paths{
    {{0, 0, 0}, {1, 0, 0}},
    {{0, 0, 0}, {0, 0.8, 0}},
    {{0, 0, 0}, {-0.8, 0, 0}},
    {{0, 0, 0}, {0, 0, 0.9}},
    {{0, 0, 0}, {0.7, 0.4, 0.6}},
    {{0, 0, 0}, {0.5, 0.1, 0}, {1, -0.1, 0}, {1.5, 0, 0}},
    {{0, 0, 0}, {0.7, 0, 0}, {0, 0, 0}},
    {{0, 0, 0}, {.8, 0, 0}, {.8, .8, 0}, {0, .8, 0}, {0, 0, 0}},
    {{0, 0, 0}, {.4, .15, 0}, {.8, -.15, 0}, {1.2, 0, 0}}};
  paths.push_back({{0, 0, 0}, {0, -.8, 0}});
  std::vector<Pose> smooth_s, bezier, reverse_curve;
  for (int i = 0; i <= 40; ++i) {
    double t = i / 40.;
    smooth_s.push_back({1.8 * t, .22 * std::sin(2 * chassis::pi * t), 0});
    double x = 3 * (1 - t) * (1 - t) * t * .5 + 3 * (1 - t) * t * t * 1.1 + t * t * t * 1.6;
    double y = 3 * (1 - t) * t * t * .6 + t * t * t * .6;
    double dx = 3 * ((1 - t) * (1 - t) * .5 + 2 * (1 - t) * t * .6 + t * t * .5),
      dy = 3 * 2 * (1 - t) * t * .6;
    double yaw = std::atan2(dy, dx);
    bezier.push_back({x, y, yaw});
    reverse_curve.push_back({-x, -y, yaw});
  }
  paths.push_back(smooth_s);
  paths.push_back(bezier);
  paths.push_back(reverse_curve);
  paths.push_back({{0, 0, 0}, {.8, 0, -.9}});
  const auto direction_start = paths.size();
  const std::array<double, 4> initial_yaws{
    chassis::pi / 2, -chassis::pi / 2, chassis::pi, chassis::pi};
  for (double yaw : initial_yaws) {
    paths.push_back({{0, 0, yaw}, {12, 0, 0}});
  }
  std::vector<double> times;
  for (int plant = 0; plant < 2; ++plant) {
    for (std::size_t scenario = 0; scenario < paths.size(); ++scenario) {
      const bool check_direction = scenario >= direction_start;
      const bool expect_reverse = scenario == direction_start + 3;
      config.geometric_heading_allow_reverse = check_direction && scenario != direction_start + 2;
      Controller controller(config);
      chassis::Generator executor(config.geometry, config.limits);
      swerve_mppi_ros::PathHandler path;
      path.set(paths[scenario]);
      swerve_mppi_ros::GoalChecker goal;
      State s;
      s.generator.valid = true;
      if (check_direction) {s.pose.yaw = paths[scenario].front().yaw;}
      bool reached = false, motion_started = false;
      PathView reference(paths[scenario]);
      double square_error = 0, peak = 0, settled_since = -1;
      double direction_error = 0, longitudinal_speed = 0;
      int direction_observations = 0;
      int observations = 0, tracking_observations = 0, tracking_stopped = 0;
      for (int step = 0; step < 800; ++step) {
        Input input;
        input.state = s;
        const auto previous_section = path.section();
        bool preview_reaches_goal = false;
        input.path = path.local(s.pose, 3.0, s.velocity, &preview_reaches_goal);
        input.preview_reaches_goal = preview_reaches_goal;
        if (path.section() != previous_section) {controller.reset();}
        input.goal = path.tracking_goal();
        input.goal_active = path.tracking_goal_active();
        auto result = controller.compute(input);
        if (result.completed_transition) {path.recover(s.pose);}
        times.push_back(result.compute_ms);
        if (result.status != Status::Ok) {throw std::runtime_error("no valid closed-loop command");}
        for (int tick = 0; tick < 5; ++tick) {
          auto out = executor.step(
            {result.command.velocity.vx, result.command.velocity.vy, result.command.velocity.wz},
            {s.steering, s.wheel_speeds}, s.generator, 0.01);
          auto v = chassis::forward(config.geometry, {s.steering, s.wheel_speeds});
          auto p = chassis::integrate({s.pose.x, s.pose.y, s.pose.yaw}, v, 0.01);
          s.pose = {p.x, p.y, p.yaw};
          auto response_limits = config.limits;
          response_limits.steering_rate *= 0.8;
          auto target = out.state.command;
          {
            // Independent nominal and 20% slower servo responses.
            const double gain = 1 - std::exp(-0.01 / (plant == 0 ? .10 : .12));
            for (std::size_t i = 0; i < 4; ++i) {
              target.steering[i] = s.steering[i] + gain * (target.steering[i] - s.steering[i]);
            }
          }
          auto joints =
            chassis::response({s.steering, s.wheel_speeds}, target, response_limits, 0.01);
          s.generator = out.state;
          s.steering = joints.steering;
          s.wheel_speeds = joints.speed;
          v = chassis::forward(config.geometry, joints);
          s.velocity = {v.vx, v.vy, v.wz};
        }
        double dv = std::hypot(
          result.command.velocity.vx - s.requested.vx, result.command.velocity.vy - s.requested.vy);
        double dw = std::abs(result.command.velocity.wz - s.requested.wz);
        if (
          dv > config.limits.linear_acceleration * .05 + 1e-7 ||
          dw > config.limits.angular_acceleration * .05 + 1e-7)
        {
          throw std::runtime_error("request slew exceeded");
        }
        s.requested = result.command.velocity;
        if (check_direction && s.pose.x >= 4 && s.pose.x <= 9) {
          direction_error += std::abs(wrap_angle(s.pose.yaw - (expect_reverse ? chassis::pi : 0)));
          longitudinal_speed += s.velocity.vx;
          ++direction_observations;
        }
        auto match = reference.match(s.pose);
        square_error += match.error * match.error;
        peak = std::max(peak, match.error);
        ++observations;
        double wheel_peak = 0;
        for (double v : s.wheel_speeds) {
          wheel_peak = std::max(wheel_peak, std::abs(v));
        }
        motion_started |= wheel_peak >= .05;
        const PathView local(input.path);
        const bool terminal_pose_adjustment =
          input.goal_active &&
          local.length() - local.start_match(s.pose).arc <= config.goal_heading_activation_distance;
        if (motion_started && !terminal_pose_adjustment) {
          ++tracking_observations;
          tracking_stopped += wheel_peak < .05;
        }
        if (wheel_peak >= .05) {
          settled_since = -1;
        } else if (settled_since < 0) {
          settled_since = step * .05;
        }
        if (
          path.goal_active() && goal.reached(s, path.goal(), step * 0.05) && settled_since >= 0 &&
          step * .05 - settled_since >= .3)
        {
          reached = true;
          std::cout << "plant=" << plant << " scenario=" << scenario
                    << " simulated_s=" << step * 0.05 << " error=" << distance(s.pose, path.goal())
                    << " rms=" << std::sqrt(square_error / observations) << " peak=" << peak
                    << " stopped=" << static_cast<double>(tracking_stopped) / std::max(1,
            tracking_observations)
                    << '\n';
          if (
            std::sqrt(square_error / observations) > .03 || peak > .075 ||
            static_cast<double>(tracking_stopped) / std::max(1, tracking_observations) > .55)
          {
            throw std::runtime_error("closed-loop tracking quality gate failed");
          }
          break;
        }
      }
      if (!reached) {
        std::cerr << "failed scenario " << scenario << " pose=" << s.pose.x << ',' << s.pose.y
                  << ',' << s.pose.yaw << '\n';
        return 1;
      }
      if (check_direction) {
        const auto signed_speed = expect_reverse ? -longitudinal_speed : longitudinal_speed;
        if (
          direction_observations == 0 || direction_error > .35 * direction_observations ||
          signed_speed < .3 * direction_observations)
        {
          throw std::runtime_error(
            "long straight did not follow the configured direction preference");
        }
        std::cout << "direction_allow_reverse=" << config.geometric_heading_allow_reverse
                  << " initial_yaw=" << paths[scenario].front().yaw
                  << " average_heading_error_rad=" << direction_error / direction_observations
                  << " average_body_vx=" << longitudinal_speed / direction_observations << '\n';
      }
    }
  }
  std::sort(times.begin(), times.end());
  std::cout << "compute_ms P50=" << times[times.size() / 2]
            << " P95=" << times[times.size() * 95 / 100]
            << " P99=" << times[times.size() * 99 / 100] << '\n';
}
