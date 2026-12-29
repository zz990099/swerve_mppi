// Copyright 2026 zz990099
// SPDX-License-Identifier: Apache-2.0

#include <iostream>
#include <stdexcept>

#include "swerve_mppi/controller.hpp"
#include "swerve_mppi_ros/command_stamp_guard.hpp"
#include "swerve_mppi_ros/control_support.hpp"
#include "swerve_mppi_ros/costmap_critic.hpp"
using swerve_mppi::Config;
using swerve_mppi::GoalPoseTolerance;
using swerve_mppi::Input;
using swerve_mppi::Pose;
using swerve_mppi::State;
using swerve_mppi::Status;
using swerve_mppi::Trajectory;
using swerve_mppi::Velocity;
using swerve_mppi_ros::ChassisFeedback;
using swerve_mppi_ros::CommandStampGuard;
using swerve_mppi_ros::CostmapCritic;
using swerve_mppi_ros::GoalChecker;
using swerve_mppi_ros::PathHandler;
using swerve_mppi_ros::command_interval;
using swerve_mppi_ros::longitudinal_request_sample;
void check(bool c, const char * m)
{
  if (!c) {throw std::runtime_error(m);}
}
int main()
{
  try {
    std::int64_t clock_ns = 10;
    swerve_mppi_ros::FeedbackBuffer buffer([&]() {return clock_ns;});
    ChassisFeedback sample;
    sample.feedback_valid = true;
    buffer.update(sample, 10, 9, 2);
    const auto snapshot = buffer.read();
    buffer.update(sample, 13, 12, 2);
    check(buffer.read().state_stamp == 10, "future state keeps the last healthy sample");
    clock_ns = 11;
    buffer.update(sample, 11, 10, 2);
    check(snapshot.state_stamp == 10, "in-flight sample remains immutable");
    sample.fault = true;
    clock_ns = 12;
    buffer.update(sample, 12, 11, 2);
    sample.fault = false;
    clock_ns = 13;
    buffer.update(sample, 13, 12, 2);
    check(
      buffer.read().invalidations != snapshot.invalidations,
      "a recovered fault still invalidates the in-flight batch");
    clock_ns = 1;
    buffer.update(sample, 1, 1, 2);
    check(
      buffer.read().state_stamp == 1 && buffer.read().epoch == 1,
      "clock rewind starts a fresh stream");
    clock_ns = 1000;
    buffer.update(sample, 1000, 1000, 2);
    clock_ns = 1005;
    const auto cycle = buffer.read();
    clock_ns = 1003;
    buffer.update(sample, 1003, 1003, 2);
    clock_ns = 1006;
    const auto next = buffer.read();
    check(
      next.epoch == cycle.epoch + 1 && next.invalidations != cycle.invalidations &&
      next.state_stamp == 1003,
      "a rewind between control and feedback must reset the optimizer epoch");
    clock_ns = 1004;
    check(!buffer.read().measured, "control cannot reuse feedback after a clock rewind");
    buffer.invalidate();
    check(!buffer.read().measured, "invalid samples must not be retained");

    CommandStampGuard stamps;
    const std::int64_t tick = 1'795'052'806'810'000'000;
    check(!stamps.accept(tick, 0, false), "an uninitialized clock cannot forward commands");
    check(!stamps.accept(tick + 31'000'000, tick, false), "reject implausible future motion");
    check(stamps.accept(tick, tick, false) == tick, "keep the normal publication stamp");
    check(!stamps.accept(tick, tick, false), "drop duplicate motion without refreshing it");
    const auto stop = stamps.accept(tick, tick, true);
    check(
      stop && static_cast<double>(*stop) * 1e-9 > static_cast<double>(tick) * 1e-9,
      "same-tick zero remains newer in chassis double-second comparisons");
    check(!stamps.accept(tick, tick, true), "a frozen clock cannot refresh the stop");
    check(!stamps.accept(tick, tick, false), "same-tick motion cannot override the stop");
    check(!stamps.accept(tick - 1, tick, false), "discard older motion");
    check(
      stamps.accept(tick + 5'000'000, tick + 5'000'000, false) == tick + 5'000'000,
      "the next clock tick keeps the original source stamp");
    check(stamps.accept(5'000'000, 5'000'000, false) == 5'000'000, "reset after clock rewind");
    CommandStampGuard boundary;
    const auto edge = tick + 30'000'000;
    check(
      boundary.accept(edge, tick, false) == edge - 1'000,
      "reserve space for a stop at the 30 ms future limit");
    check(boundary.accept(edge, tick, true) == edge, "same-tick stop fits at the future limit");
    check(!boundary.accept(edge, tick, true), "stop at the limit remains idempotent");
    check(!boundary.accept(edge, tick, false), "motion cannot supersede the stop at the limit");
    check(!boundary.accept(edge + 1, tick + 1, false), "keep stamps distinct as double seconds");
    check(
      boundary.accept(edge + 5'000'000, tick + 5'000'000, false) == edge + 4'999'000,
      "motion resumes after the clock advances");
    GoalChecker checker;
    State state;
    Pose goal;
    check(!checker.reached(state, goal, 1), "settle start");
    check(checker.reached(state, goal, 1.31), "settle complete");
    state.velocity.vx = 0.1;
    check(!checker.reached(state, goal, 1.4), "moving is not reached");
    state.velocity = {};
    state.pose.yaw = 0.2;
    check(!checker.reached(state, goal, 1.5), "heading required");
    state.pose = {.05, 0, GoalPoseTolerance{}.yaw};
    check(!checker.reached(state, goal, 2), "tolerance boundary still requires settle time");
    check(checker.reached(state, goal, 2.31), "five centimetres and five degrees are accepted");
    state.pose.x = .051;
    check(!checker.reached(state, goal, 2.32), "position outside tolerance resets settling");
    ChassisFeedback feedback;
    const Velocity previous_request{0, 0, .5032162754420483};
    feedback.state.requested = previous_request;
    feedback.accepted_command_stamp = 44.285;
    check(
      std::abs(command_interval(44.3, 44.28, previous_request, feedback) - .015) < 1e-9,
      "the previous publication, rather than the plugin return, bounds angular braking");
    feedback.accepted_command_stamp = 44.23;
    check(
      std::abs(command_interval(44.3, 44.28, previous_request, feedback) - .015) < 1e-9,
      "an older echo of the same request cannot lengthen the slew interval");
    feedback.accepted_command_stamp = 44.28;
    feedback.state.requested.wz = .6;
    check(
      std::abs(command_interval(44.3, 44.28, previous_request, feedback) - .015) < 1e-9,
      "an unrelated chassis request cannot override the handoff allowance");
    const auto first = longitudinal_request_sample({}, .4, 0);
    const auto second = longitudinal_request_sample(first, .43, .06);
    check(
      first && !first->acceleration && second && second->acceleration &&
        std::abs(*second->acceleration - .5) < 1e-12 && second->dt == .06,
      "longitudinal acceleration uses the actual publication interval");
    const auto restarted = longitudinal_request_sample(second, .45, 0);
    check(
      restarted && restarted->speed == .45 && !restarted->acceleration &&
        !longitudinal_request_sample(second, std::nullopt, .05),
      "clock discontinuities and maneuvers do not carry longitudinal acceleration");
    PathHandler path;
    path.set({{0, 0, 0}, {.8, 0, 0}, {.8, .8, 0}, {0, .8, 0}, {0, 0, 0}});
    auto local = path.local({0, 0, 0});
    check(local.size() > 2, "sharp corners remain in the preview");
    check(!path.goal_active(), "closed path cannot finish at the start");
    path.set({{0, 0, 0}, {1, 0, 0}, {0, 0, 0}, {0, 1, 0}, {0, 0, 0}});
    bool reaches_goal = true;
    auto coincident = path.local({0, 0, 0}, 2, {}, &reaches_goal);
    check(
      distance(coincident.back(), path.goal()) == 0 && !reaches_goal,
      "a crop ending at coincident coordinates is not the ordered endpoint");
    path.local({0, 0, 0}, 4, {}, &reaches_goal);
    check(reaches_goal, "the full preview contains the ordered endpoint");
    path.set({{0, 0, 0}, {.8, 0, 0}, {.8, .8, 0}, {0, .8, 0}, {0, 0, 0}});
    path.local({0, 0, 0});
    path.local({.8, 0, 0});
    path.local({.8, .8, 0});
    check(!path.goal_active(), "ordered square still has two legs remaining");
    path.local({0, .8, 0});
    check(!path.goal_active(), "final leg activation uses remaining arc length");
    path.local({0, .4, 0});
    check(path.goal_active(), "final approach activates by distance");
    path.set({{0, 0, 0}, {1, 0, 0}, {0, 0, 0}});
    path.local({0, 0, 0});
    check(!path.goal_active(), "return endpoint cannot attract at startup");
    path.local({1, 0, 0});
    path.local({.4, 0, 0});
    check(path.goal_active(), "return leg reaches final approach");
    std::vector<Pose> dense;
    for (int i = 0; i <= 40; ++i) {
      dense.push_back({0, .8 * i / 40, 0});
    }
    PathHandler sparse, sampled;
    sparse.set({{0, 0, 0}, {0, .8, 0}});
    sampled.set(dense);
    for (double y : {0., .315, .5, .7}) {
      auto a = sparse.local({0, y, 0}), b = sampled.local({0, y, 0});
      check(
        distance(a.front(), b.front()) < 1e-9,
        "sampling does not move local origin ahead of robot");
      check(
        std::abs(sparse.remaining() - sampled.remaining()) < 1e-9,
        "arc progress is sampling invariant");
      check(sparse.goal_active() == sampled.goal_active(), "goal activation is sampling invariant");
    }
    path.set({{0, 0, 1.2}});
    check(path.goal_active(), "rotation remains terminal");
    path.set({{0, 0, 0}, {1, 0, 0}, {1, 0, 1.57}, {1, 1, 1.57}});
    auto incoming = path.local({.99, 0, 0}, 3., {.1, 0, 0});
    check(
      !path.rotating() && incoming.back().y == 1 && incoming.back().yaw == 1.57,
      "intermediate zero-distance yaw is ignored while final yaw is retained");
    path.set({{0, 0, 3.12}, {0, 0, -3.12}, {0, 0, -3.12}, {1, 0, -3.12}});
    auto collapsed = path.local({0, 0, 3.12});
    check(
      !path.rotating() && collapsed.back().x == 1 && path.goal().yaw == -3.12,
      "duplicate waypoint yaw is collapsed without losing final orientation");
    path.set({{0, 0, 0}, {.8, 0, 0}, {.8, .8, 0}, {0, .8, 0}, {0, 0, 0}});
    path.local({0, 0, 0});
    path.recover({0, 0, 0});
    check(!path.goal_active(), "transition rejoin cannot jump to the coincident final leg");
    path.recover({.8, .02, 0});
    check(path.remaining() > 3., "transition rejoin cannot cross an unreached mandatory corner");
    path.set({{0, 0, 0}, {10, 0, 0}});
    for (int i = 0; i <= 100; ++i) {
      path.local({i * .01, .05, 0});
    }
    check(path.progress_arc() > .99, "parallel tracking with five centimetres offset");
    path.local({1, .4, 0});
    for (int i = 1; i <= 100; ++i) {
      path.local({1 + i * .01, .4, 0});
    }
    path.local({2, 0, 0});
    check(path.progress_arc() > 1.99, "rejoin after a lateral detour");
    // The outbound leg is within capture range and a later lap passes even closer.
    std::vector<Pose> lap;
    for (int i = 0; i <= 180; ++i) {
      const double a = i * swerve_chassis_core::pi / 90.;
      lap.push_back(
        {std::sin(a), 1 - std::cos(a) + .05 * (1 - a / (2 * swerve_chassis_core::pi)), 0});
    }
    path.set(lap);
    path.local(lap.front());
    path.local({0, -4, 0});
    path.local({0, -8, 0});
    path.local({0, 0, 0});
    check(path.progress_arc() < .1, "rejoin the earliest nearby lap");
    CostmapCritic critic;
    std::uint8_t bytes[] = {0, 254, 255, 253};
    Input input;
    input.map = {bytes, 2, 2, 1, 0, 0};
    Config config;
    std::vector<Trajectory> batch(4);
    for (auto & t : batch) {
      t.states.resize(1);
    }
    batch[0].states[0].pose = {0.5, 0.5, 0};
    batch[1].states[0].pose = {1.5, 0.5, 0};
    batch[2].states[0].pose = {0.5, 1.5, 0};
    batch[3].states[0].pose = {1.5, 1.5, 0};
    std::vector<double> costs(4);
    critic.score({input, config}, batch, costs);
    check(
      costs[0] == 0 && !std::isfinite(costs[1]) && !std::isfinite(costs[2]) &&
        !std::isfinite(costs[3]),
      "ROS-injected grid cost");
    std::vector<std::uint8_t> cells(400, 0);
    cells[10 * 20 + 12] = 254;
    input.map = {cells.data(), 20, 20, 0.1, -1, -1};
    Trajectory swept;
    swept.states.resize(2);
    swept.states[0].pose = {0, 0, 0};
    swept.states[1].pose = {0.6, 0, 0};
    costs = {0};
    critic.score({input, config}, {swept}, costs);
    check(!std::isfinite(costs[0]), "collision between rollout endpoints");
    swept.states.resize(1);
    swept.states[0].pose = {0, 0, 0};
    CostmapCritic footprint(5, true, 0.3);
    costs = {0};
    footprint.score({input, config}, {swept}, costs);
    check(!std::isfinite(costs[0]), "footprint edge collision away from center");
    cells[10 * 20 + 12] = 253;
    costs = {0};
    footprint.score({input, config}, {swept}, costs);
    check(std::isfinite(costs[0]), "footprint edge may enter the inscribed inflation band");
    cells.assign(400, 0);
    costs = {0};
    footprint.score({input, config}, {swept}, costs);
    check(costs[0] == 0, "empty map fast path remains collision free");
    swept.states[0].pose = {.95, 0, 0};
    costs = {0};
    footprint.score({input, config}, {swept}, costs);
    check(!std::isfinite(costs[0]), "empty map fast path preserves footprint bounds");
    swept.states[0].pose = {0, 0, 0};
    cells[10 * 20 + 12] = 254;
    costs = {0};
    footprint.score({input, config}, {swept}, costs);
    check(!std::isfinite(costs[0]), "new obstacle immediately disables empty map fast path");
    CostmapCritic rectangle;
    rectangle.set_footprint({{-.45, -.08}, {.45, -.08}, {.45, .08}, {-.45, .08}});
    costs = {0};
    rectangle.score({input, config}, {swept}, costs);
    check(!std::isfinite(costs[0]), "lethal cell inside a polygon");
    cells[10 * 20 + 12] = 0;
    cells[13 * 20 + 13] = 254;
    swept.states.resize(2);
    swept.states[1].pose = {0, 0, 1.5707963267948966};
    costs = {0};
    rectangle.score({input, config}, {swept}, costs);
    check(!std::isfinite(costs[0]), "corner swept by in-place rotation");
    input.state.generator.valid = true;
    input.path = {{0, 0, 0}, {.5, 0, 0}};
    input.goal = input.path.back();
    cells[10 * 20 + 10] = 254;
    auto blocked =
      swerve_mppi::Controller(config, {std::make_shared<CostmapCritic>()}).compute(input);
    check(
      blocked.status == Status::NoSolution && blocked.diagnostics.collision_rejected > 0,
      "validated brake cannot override collision rejection");
    std::cout << "ROS support tests passed\n";
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
