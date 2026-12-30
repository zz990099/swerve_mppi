// Copyright 2026 zz990099
// SPDX-License-Identifier: Apache-2.0

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

#include "swerve_mppi/controller.hpp"
#include "swerve_mppi/reference.hpp"
using swerve_mppi::Config;
using swerve_mppi::Controller;
using swerve_mppi::Critic;
using swerve_mppi::CriticContext;
using swerve_mppi::Input;
using swerve_mppi::LongitudinalRequestSample;
using swerve_mppi::Model;
using swerve_mppi::PathView;
using swerve_mppi::Pose;
using swerve_mppi::ReferenceProfile;
using swerve_mppi::Rejection;
using swerve_mppi::State;
using swerve_mppi::Status;
using swerve_mppi::TrackingCost;
using swerve_mppi::Trajectory;
using swerve_mppi::Velocity;
using swerve_mppi::rotate_velocity;
using swerve_mppi::tracking_critics;
void check(bool condition, const char * message)
{
  if (!condition) {throw std::runtime_error(message);}
}
class Reject final : public Critic
{
public:
  void score(const CriticContext &, const std::vector<Trajectory> &, std::vector<double> & costs)
  const override
  {
    for (auto & c : costs) {c = std::numeric_limits<double>::infinity();}
  }
};
class BrakeOnly final : public Critic
{
public:
  void score(
    const CriticContext &, const std::vector<Trajectory> & batch,
    std::vector<double> & costs) const override
  {
    for (std::size_t i = 0; i < batch.size(); ++i) {
      const auto u = batch[i].controls.back();
      const auto first = batch[i].controls.front();
      if (
        std::hypot(u.vx, u.vy) + std::abs(u.wz) > 1e-9 ||
        std::abs(first.vx - .255) + std::abs(first.vy) + std::abs(first.wz) > 1e-9)
      {
        costs[i] = std::numeric_limits<double>::infinity();
      }
    }
  }
};
class RejectRetiming final : public Critic
{
public:
  void score(
    const CriticContext & context, const std::vector<Trajectory> &,
    std::vector<double> & costs) const override
  {
    if (context.input.dt < .04) {
      for (auto & cost : costs) {cost = std::numeric_limits<double>::infinity();}}
  }
};
class ThrowingCritic final : public Critic
{
public:
  void score(
    const CriticContext &, const std::vector<Trajectory> &, std::vector<double> &) const override
  {
    throw std::runtime_error("injected critic failure");
  }
};
void check_steering_recovery()
{
  Config c;
  // An outgoing leg may look like a fresh straight after path cropping.
  // It must keep a stable steering intent instead of restarting turn-first.
  Input outgoing;
  outgoing.path = {{0, 0, 0}, {3, 0, 0}};
  outgoing.goal = outgoing.path.back();
  outgoing.goal_active = false;
  outgoing.state.generator.valid = true;
  Controller resumed(c);
  outgoing.state.velocity.vx = .1;
  outgoing.state.wheel_speeds.fill(1.);
  outgoing.state.generator.command.speed.fill(1.);
  check(resumed.compute(outgoing).status == Status::Ok, "initial translation");
  outgoing.state = {};
  outgoing.state.generator.valid = true;
  outgoing.path = {{0, 0, 0}, {2, 2, 0}};
  outgoing.goal = outgoing.path.back();
  const auto restart = resumed.compute(outgoing);
  check(
    restart.status == Status::Ok && restart.reorientation_active &&
    restart.command.velocity.vx > 0 && restart.command.velocity.vy > 0,
    "a mid-route stop retains the outgoing steering intent");
  Input tight_curve;
  tight_curve.state.generator.valid = true;
  tight_curve.goal_active = false;
  tight_curve.speed_preview.previous_speed = .09;
  for (int i = 0; i <= 100; ++i) {
    const double a = 1.07 + i * .02;
    tight_curve.path.push_back(
      {.3 * (std::sin(a) - std::sin(1.07)), .3 * (std::cos(1.07) - std::cos(a)), 0});
  }
  const auto early = resumed.compute(tight_curve);
  check(
    early.status == Status::Ok && early.branch_phase == 2,
    "a stopped slow turn can align before a wrap 15 cm ahead");
  resumed.reset();
  check(
    resumed.compute(tight_curve).branch_phase == 0,
    "early alignment requires an established tracking leg");
  resumed.reset();
  check(!resumed.compute(outgoing).reorientation_active, "new routes can turn first again");
  Input final_turn;
  final_turn.path = {{0, 0, 0}, {.04, 0, 0}};
  final_turn.goal = final_turn.path.back();
  final_turn.state.generator.valid = true;
  final_turn.state.pose.yaw = -1.4;
  final_turn.state.steering = swerve_chassis_core::inverse(c.geometry, {0, 0, 1}).steering;
  final_turn.state.generator.command.steering = final_turn.state.steering;
  const auto turn = Controller(c).compute(final_turn);
  check(
    turn.status == Status::Ok && !turn.motion_reference && turn.command.velocity.wz > 0,
    "terminal yaw correction must not be interrupted by another translation branch");
  Controller reject_turn(c, {std::make_shared<Reject>()});
  check(
    reject_turn.compute(final_turn).status == Status::NoSolution,
    "terminal yaw correction still respects hard rejection");
}
void check_curve_profile(const Config & c)
{
  // A constant radius has a constant steering-rate speed cap, even
  // when the waypoint spacing differs from the 25 mm profile grid.
  for (int segments : {32, 45, 160}) {
    std::vector<Pose> arc;
    for (int i = 0; i <= segments; ++i) {
      const double angle = swerve_chassis_core::pi * i / segments;
      arc.push_back({.4 * std::sin(angle), .4 * (1 - std::cos(angle)), 0});
    }
    ReferenceProfile curve(arc, c);
    const double expected = .4 * .8 * c.limits.tracking_tolerance / c.steering_time_constant;
    for (double s = .4; s < .86; s += .01) {
      check(std::abs(curve.speed(s) - expected) < .005, "stable steering rate on a circle");
    }
  }
  // A 20 cm chord across these turns is straight. The wheels still
  // have to reverse their steering direction every 10 cm.
  std::vector<Pose> alternating{{0, 0, 0}};
  for (int i = 0; i < 20; ++i) {
    const double angle = i % 2 ? -.12 : .12;
    const auto p = alternating.back();
    alternating.push_back({p.x + .1 * std::cos(angle), p.y + .1 * std::sin(angle), 0});
  }
  ReferenceProfile plan(alternating, c);
  State state;
  ReferenceProfile preview(alternating, c, {&plan, 0, {}}, 0, .05, &state);
  for (int i = 4; i <= 16; ++i) {
    const double arc = i * .1;
    check(plan.speed(arc) <= .101, "opposite turns retain the local steering cap");
    check(preview.speed(arc) <= .101, "a measured preview respects alternating turns");
  }
  // Splitting straight legs must not turn a single sub-stop bend into
  // a smooth arc or hide its local steering demand from a measured preview.
  for (double angle : {-.24, .24}) {
    for (int segments : {1, 10, 50}) {
      std::vector<Pose> bend;
      for (int i = 0; i <= segments; ++i) {
        bend.push_back({static_cast<double>(i) / segments, 0, 0});
      }
      for (int i = 1; i <= segments; ++i) {
        const double d = static_cast<double>(i) / segments;
        bend.push_back({1 + d * std::cos(angle), d * std::sin(angle), 0});
      }
      if (segments == 10) {bend.insert(bend.begin() + segments, Pose{1, 0, .8});}
      ReferenceProfile shared(bend, c);
      ReferenceProfile measured(bend, c, {&shared, 0, {}}, 0, .05, &state);
      check(shared.speed(1) > .09 && shared.speed(1) <= .101, "isolated bend speed cap");
      check(measured.speed(1) <= .101, "preview inherits isolated bend cap");
    }
  }
  ReferenceProfile corner({{0, 0, 0}, {.5, 0, 0}, {.5, .5, 0}}, c);
  check(corner.speed(.5) < 1e-8, "a mandatory corner still requires a stop");
  check(corner.unit(.49, 0).vx > .99, "the tracking tangent cannot cut a corner");
}
int main()
{
  try {
    Config c;
    Model model(c);
    State state;
    state.generator.valid = true;
    for (std::size_t count : {7, 9, 24}) {
      Config cfg = c;
      cfg.samples = count;
      cfg.iterations = 2;
      Controller repeated(cfg);
      Input input;
      input.state = state;
      input.path = {{0, 0, 0}, {1, 0, 0}};
      input.goal = input.path.back();
      const auto first = repeated.compute(input);
      repeated.reset();
      const auto second = repeated.compute(input);
      check(
        first.status == Status::Ok && second.status == Status::Ok &&
        first.evaluated == second.evaluated && first.evaluated >= count * cfg.iterations &&
        first.cost == second.cost && first.command.velocity.vx == second.command.velocity.vx &&
        first.command.velocity.vy == second.command.velocity.vy &&
        first.command.velocity.wz == second.command.velocity.wz,
        "reused rollout batches must preserve seeded evaluation order");
    }
    Config limited = c;
    limited.max_speed = .2;
    Model limited_model(limited);
    State entry = state;
    entry.requested = {.8, 0, 0};
    const auto braking = limited_model.condition({.2, 0, 0}, entry.requested, {}, .05);
    check(std::abs(braking.vx - .755) < 1e-9, "speed zone entry respects request slew");
    const auto braking_trace = limited_model.rollout(entry, {braking});
    check(
      braking_trace.valid && std::abs(braking_trace.controls.front().vx - braking.vx) < 1e-9,
      "rollout preserves conditioned zone-entry request");
    std::vector<Pose> coupled{{0, 0, 0}, {1, 0, .8}};
    Config slower = c;
    slower.steering_time_constant *= 2;
    ReferenceProfile profile(coupled, c), slow_profile(coupled, slower);
    ReferenceProfile geometric_only({{0, 0, -2.4}, {.5, 0, 1.7}, {1, 0, .8}}, c);
    ReferenceProfile owned(std::vector<Pose>{{0, 0, 0}, {1, 0, 0}}, c);
    check(owned.speed(.3) > 0, "profile owns temporary path storage");
    check(
      slow_profile.speed(.3) <= profile.speed(.3) && profile.speed(1) == 0,
      "reference slows for servo lag and stops at the endpoint");
    check(
      std::abs(profile.speed(.3) - geometric_only.speed(.3)) < 1e-12 &&
        std::abs(profile.unit(.3, .4).vx - geometric_only.unit(.3, .4).vx) < 1e-12 &&
        profile.unit(.3, .4).wz == 0 && geometric_only.unit(.3, .4).wz == 0,
      "intermediate waypoint yaw cannot change the geometric reference");
    check_curve_profile(c);
    std::vector<Pose> lateral_path{{0, 0, 0}, {0, .8, 0}};
    ReferenceProfile lateral_profile(lateral_path, c);
    auto direction = lateral_profile.unit(.2, 0);
    check(
      std::abs(direction.vx) < 1e-9 && direction.vy > .99 && direction.wz == 0,
      "reference preserves body heading during lateral travel");
    std::vector<Pose> reverse_path{{0, 0, 0}, {-.8, 0, 0}};
    ReferenceProfile reverse_profile(reverse_path, c);
    check(
      reverse_profile.unit(.2, 0).vx < -.99,
      "reverse reference does not rotate body heading to path tangent");
    std::vector<Pose> crossing{{0, 0, 0}, {.1, .1, 0}, {.2, 0, 0}, {.1, -.1, 0}, {.001, 0, 0}};
    check(
      PathView(crossing).start_match({.001, 0, 0}).arc < .01,
      "a closer future crossing cannot initialize progress at the end of the preview");
    std::vector<Pose> ring;
    for (int i = 0; i <= 80; ++i) {
      const double a = 2 * swerve_chassis_core::pi * i / 80;
      ring.push_back({.5 * std::sin(a), .5 * (1 - std::cos(a)), 0});
    }
    check(
      PathView(ring).start_match({-.001, 0, 0}).arc < .02,
      "smooth return leg cannot capture noisy initial matching");
    Input ring_input;
    ring_input.state.generator.valid = true;
    ring_input.state.pose.x = -.001;
    ring_input.path = ring;
    ring_input.goal = ring.back();
    ring_input.goal_active = false;
    const auto ring_result = Controller(c).compute(ring_input);
    check(
      ring_result.status == Status::Ok && ring_result.reference_speed > .05,
      "self-crossing preview cannot create a false terminal speed at startup");
    std::vector<Pose> return_path{{0, 0, 0}, {.7, 0, 0}, {0, 0, 0}};
    check(
      PathView(return_path).match_ordered({.1, 0, 0}, .67, 1.4).arc < .7,
      "prediction cannot skip an unvisited return checkpoint");
    std::vector<Pose> corner_path{{0, 0, 0}, {.8, 0, 0}, {.8, .8, 0}};
    ReferenceProfile corner_profile(corner_path, c);
    check(
      corner_profile.unit(.79, 0).vx > .99 && corner_profile.unit(.8, 0).vy > .99,
      "mandatory corner does not smear steering into the incoming segment");
    ReferenceProfile overlap_a({{.2, 0, 0}, {.8, 0, 0}, {.8, .7, 0}}, c, {&corner_profile, .2, {}});
    ReferenceProfile overlap_b(
      {{.24, 0, 0}, {.8, 0, 0}, {.8, .6, 0}}, c, {&corner_profile, .24, {}});
    check(
      std::abs(overlap_a.speed(.35) - overlap_b.speed(.31)) < 1e-12 && overlap_a.speed(.6) < 1e-8 &&
        overlap_b.speed(.56) < 1e-8,
      "overlapping previews share the speed envelope and stop at the ordered corner");
    ReferenceProfile released({{0, 0, 0}, {1, 0, 0}}, c, {&profile, 0, .1}, .2, .05);
    check(
      std::abs(released.speed(.2) - (.1 + .7 * c.limits.linear_acceleration * .05)) < 1e-12 &&
        released.limiting_reason(.2) == 128 && released.speed(1) == 0,
      "reference ramps up from the previous cycle and honors an immediate lower cap");
    std::vector<Pose> arc;
    for (int i = 0; i <= 220; ++i) {
      const double theta = i * .01;
      arc.push_back({1.5 * std::sin(theta), 1.5 * (1 - std::cos(theta)), 0});
    }
    ReferenceProfile arc_plan(arc, c);
    ReferenceProfile arc_preview(arc, c, {&arc_plan, 0, {}}, 0, .05, &state);
    const double probe = 2.35;
    const double branch = arc_preview.next_branch(probe);
    check(
      arc_plan.next_branch(probe) < 0 && branch >= 0 && branch < .05 &&
        arc_preview.speed(probe) < arc_plan.speed(probe) &&
      (arc_preview.limiting_reason(probe) & 16),
      "a measured steering branch tightens the geometric envelope locally");
    for (double angle :
      {swerve_chassis_core::pi / 4, swerve_chassis_core::pi / 2, swerve_chassis_core::pi})
    {
      auto rotated = arc;
      for (auto & p : rotated) {
        const auto xy = rotate_velocity({p.x, p.y, 0}, angle);
        p = {xy.vx + 4, xy.vy - 2, angle};
      }
      auto rotated_state = state;
      rotated_state.pose = rotated.front();
      ReferenceProfile rotated_plan(rotated, c);
      ReferenceProfile rotated_preview(rotated, c, {&rotated_plan, 0, {}}, 0, .05, &rotated_state);
      for (double s = 0; s <= 3.3; s += .01) {
        check(
          std::abs(rotated_plan.speed(s) - arc_plan.speed(s)) < 1e-8,
          "the shared envelope is invariant under rigid transforms");
        check(
          std::abs(rotated_preview.speed(s) - arc_preview.speed(s)) < 1e-8,
          "the measured local speed cap is invariant under rigid transforms");
      }
      check(
        std::abs(rotated_preview.next_branch(probe) - branch) < 1e-8,
        "the measured branch is invariant under rigid transforms");
    }
    auto aligned_state = state;
    aligned_state.pose.yaw = swerve_chassis_core::pi / 4;
    ReferenceProfile aligned_preview(arc, c, {&arc_plan, 0, {}}, 0, .05, &aligned_state);
    check(
      aligned_preview.next_branch(probe) < 0 &&
        aligned_preview.speed(probe) > arc_preview.speed(probe),
      "the local cap follows the chassis heading, not the path frame axes");
    Input jerk_input;
    jerk_input.path = {{0, 0, 0}, {3, 0, 0}};
    jerk_input.state.requested = {.4, 0, 0};
    jerk_input.previous_longitudinal_request = LongitudinalRequestSample{.4, .4, .05};
    auto trajectory = [&](Velocity next) {
        Trajectory prediction;
        prediction.controls = {next};
        prediction.states = {jerk_input.state, jerk_input.state};
        return prediction;
      };
    std::vector<TrackingCost> breakdown;
    const std::vector<Trajectory> requests{
      trajectory({.42, 0, 0}), trajectory({.38, 0, 0}), trajectory({.42, .01, 0})};
    std::vector<double> jerk_costs(requests.size(), 0);
    tracking_critics().front()->score({jerk_input, c, nullptr, &breakdown}, requests, jerk_costs);
    check(
      breakdown[0].longitudinal_jerk<1e-10 && breakdown[1].longitudinal_jerk>.01 &&
        breakdown[2].longitudinal_jerk < 1e-10,
      "longitudinal jerk penalizes reversing acceleration without charging transverse changes");
    jerk_input.path = arc;
    jerk_input.goal_active = false;
    jerk_input.previous_longitudinal_request = LongitudinalRequestSample{.5, 0., .05};
    const PathView arc_path(arc);
    const double start_arc = .15;
    jerk_input.state.pose = arc_path.at(start_arc);
    const auto previous_unit = arc_plan.unit(start_arc - .025, -.12);
    jerk_input.state.requested = {.5 * previous_unit.vx, .5 * previous_unit.vy, 0};
    Trajectory turning;
    for (int i = 0; i <= 3; ++i) {
      const double progress = start_arc + .5 * (i > 0 ? jerk_input.dt + (i - 1) * c.model_dt : 0.);
      auto sample = jerk_input.state;
      sample.pose = arc_path.at(progress);
      sample.pose.yaw = i * .12;  // Body yaw changes independently of the path tangent.
      turning.states.push_back(sample);
      if (i == 3) {break;}
      const auto unit = arc_plan.unit(progress, sample.pose.yaw);
      turning.controls.push_back({.5 * unit.vx, .5 * unit.vy, 0});
    }
    auto speed_pulse = turning;
    speed_pulse.controls.back().vx *= 1.1;
    speed_pulse.controls.back().vy *= 1.1;
    std::vector<double> turning_costs(2, 0);
    tracking_critics().front()->score(
      {jerk_input, c, &arc_plan, &breakdown}, {turning, speed_pulse}, turning_costs);
    check(
      breakdown[0].longitudinal_jerk<1e-12 && breakdown[1].longitudinal_jerk>.01,
      "a constant-speed bend has no longitudinal jerk but a speed pulse still does");
    auto t = model.rollout(state, std::vector<Velocity>(30, {0, 0.4, 0}));
    check(t.valid && t.states.back().pose.y > 0.3, "lateral presteering rollout");
    auto combo = model.rollout(state, std::vector<Velocity>(c.horizon, {0.3, 0.15, 0.2}));
    check(
      combo.valid && combo.states.back().pose.x > 0.2 && combo.states.back().pose.y > 0.1 &&
        combo.states.back().pose.yaw > 0.2,
      "combined rollout");
    swerve_chassis_core::Generator generator(c.geometry, c.limits);
    Config step = c;
    step.model_dt = step.integration_dt;
    Model one(step);
    auto actual = generator.step(
      {0.3, 0.15, 0.2}, {state.steering, state.wheel_speeds}, state.generator, step.integration_dt);
    auto prediction = one.rollout(state, {{0.3, 0.15, 0.2}});
    check(
      prediction.states.back().generator.command.steering == actual.state.command.steering,
      "shared next-step target");
    check(
      prediction.states.back().steering[0] > 0 &&
        prediction.states.back().steering[0] < actual.state.command.steering[0],
      "measured steering lags the shared target");
    std::array<double, 4> lateral_reference;
    lateral_reference.fill(swerve_chassis_core::pi / 2);
    auto stable = model.condition({-.001, .6, .001}, {0, .6, 0}, lateral_reference, .05);
    auto stable_wheels = swerve_chassis_core::inverse(
      c.geometry, {stable.vx, stable.vy, stable.wz}, lateral_reference);
    for (double angle : stable_wheels.steering) {
      check(
        std::abs(angle - swerve_chassis_core::pi / 2) < .01,
        "small lateral correction cannot flip steering by pi");
    }
    auto bounded = model.condition({.8, .8, .8}, {}, state.steering, .05);
    check(
      std::hypot(bounded.vx, bounded.vy) <= c.limits.linear_acceleration * .05 + 1e-9 &&
        std::abs(bounded.wz) <= c.limits.angular_acceleration * .05 + 1e-9,
      "request slew follows accepted previous command");
    state.generator.valid = false;
    check(!model.rollout(state, {{0.2, 0, 0}}).valid, "missing snapshot rejected");
    state.generator.valid = true;
    Input input;
    input.state = state;
    input.path = {{0, 0, 0}, {1, 0, 0}};
    input.goal = input.path.back();
    Controller controller(c);
    auto result = controller.compute(input);
    check(
      result.status == Status::Ok && result.command.velocity.vx > 0, "valid continuous command");
    std::cout << "initial compute ms=" << result.compute_ms << '\n';
    input.state.pose.x = std::numeric_limits<double>::quiet_NaN();
    check(controller.compute(input).status == Status::InvalidInput, "invalid input");
    input.state = state;
    check(controller.compute(input).status == Status::Ok, "input recovery");
    Input lateral;
    lateral.state.generator.valid = true;
    lateral.path = {{0, 0, 0}, {0, .8, 0}};
    lateral.goal = lateral.path.back();
    Controller lateral_controller(c);
    auto lateral_result = lateral_controller.compute(lateral);
    check(
      lateral_result.status == Status::Ok && std::abs(lateral_result.command.velocity.vx) < 1e-6 &&
        std::abs(lateral_result.command.velocity.wz) < 1e-6,
      "perpendicular startup retains a pure lateral request");
    Input corner_departure = lateral;
    corner_departure.state.pose = {.79, 0, 0};
    corner_departure.path = {{.8, 0, 0}, {.8, .8, 0}};
    corner_departure.goal = corner_departure.path.back();
    check(
      Controller(c).compute(corner_departure).command.velocity.vy > 0,
      "stationary corner departure retains a presteering intent");
    Input publication = input;
    auto scheduled = controller.compute(publication);
    check(
      controller.retime(publication, .025, scheduled), "shorter publication interval revalidated");
    check(
      std::hypot(scheduled.command.velocity.vx, scheduled.command.velocity.vy) <=
        c.limits.linear_acceleration * .025 + 1e-9,
      "publication interval bounds actual outgoing request");
    check(
      scheduled.longitudinal_request_speed &&
        std::abs(*scheduled.longitudinal_request_speed - scheduled.command.velocity.vx) < 1e-12,
      "published longitudinal speed reflects the retimed command on a straight path");
    check(!controller.retime(publication, 0, scheduled), "zero publication interval rejected");
    Controller retiming_guard(c, {std::make_shared<RejectRetiming>()});
    auto guarded = retiming_guard.compute(publication);
    check(
      !retiming_guard.retime(publication, .025, guarded),
      "publication retiming cannot bypass custom hard checks");
    Controller jitter(c);
    Input timed = input;
    for (int i = 0; i < 12; ++i) {
      timed.dt = i % 2 ? .065 : .05;
      const double publication_dt = i % 2 ? .035 : .065;
      auto request = jitter.compute(timed);
      check(request.status == Status::Ok, "jitter retains a valid candidate");
      if (publication_dt < timed.dt) {
        check(jitter.retime(timed, publication_dt, request), "jitter publication revalidated");
      }
      check(
        std::hypot(
          request.command.velocity.vx - timed.state.requested.vx,
          request.command.velocity.vy - timed.state.requested.vy) <=
          c.limits.linear_acceleration * publication_dt + 1e-8,
        "variable compute latency cannot exceed publication slew");
      timed.state.requested = request.command.velocity;
    }
    Input settled = input;
    settled.path = {{0, 0, 0}};
    settled.goal = {0, 0, 0};
    settled.state.requested = {.01, 0, .05};
    const auto settled_request = Controller(c).compute(settled);
    check(
      settled_request.status == Status::Ok &&
        std::hypot(settled_request.command.velocity.vx, settled_request.command.velocity.vy) <
          1e-9 &&
        std::abs(settled_request.command.velocity.wz) < 1e-9,
      "settled terminal pose suppresses exploratory requests before Nav2 zero publication");
    check(
      Controller(c, {std::make_shared<Reject>()}).compute(settled).status == Status::NoSolution,
      "terminal hold remains subject to hard rejection");
    auto near_goal = settled;
    near_goal.state.pose = {-.04, 0, .06981317007977318};  // 4 cm and 4 degrees.
    near_goal.state.requested = {.08, 0, .08};
    auto terminal_brake = Controller(c).compute(near_goal);
    check(
      terminal_brake.status == Status::Ok && terminal_brake.command.velocity.vx > 0 &&
        terminal_brake.command.velocity.vx < near_goal.state.requested.vx &&
        std::abs(terminal_brake.command.velocity.wz) < near_goal.state.requested.wz,
      "accepted terminal pose brakes from the last request instead of jumping to zero");
    near_goal.state.requested = {};
    Controller settling(c);
    terminal_brake = settling.compute(near_goal);
    check(
      terminal_brake.status == Status::Ok &&
        std::hypot(terminal_brake.command.velocity.vx, terminal_brake.command.velocity.vy) < 1e-9 &&
        std::abs(terminal_brake.command.velocity.wz) < 1e-9,
      "accepted terminal pose holds without correcting to the exact goal");
    near_goal.goal_tolerance.yaw = .03;
    auto outside = settling.compute(near_goal);
    check(
      outside.status == Status::Ok && std::abs(outside.command.velocity.wz) > 1e-4,
      "terminal correction resumes outside the active goal checker's tolerance");
    near_goal.goal_tolerance = {};
    near_goal.allow_terminal_hold = false;
    outside = Controller(c).compute(near_goal);
    check(
      outside.status == Status::Ok && std::abs(outside.command.velocity.wz) > 1e-4,
      "terminal correction continues when the caller has no usable goal tolerances");
    auto terminal_rotation = settled;
    terminal_rotation.state.requested = {};
    terminal_rotation.path = {{0, 0, .2}};
    terminal_rotation.goal = terminal_rotation.path.back();
    const auto precise_request = Controller(c).compute(terminal_rotation);
    check(
      precise_request.status == Status::Ok && std::abs(precise_request.command.velocity.wz) > 1e-4,
      "the terminal goal critic must rotate after position is reached");
    std::array<double, 4> lateral_boundary;
    lateral_boundary.fill(-swerve_chassis_core::pi / 2);
    const auto tiny_lateral = model.condition({-1e-9, -.0025, 0}, {}, lateral_boundary, .05);
    const auto tiny_wheels = swerve_chassis_core::inverse(
      c.geometry, {tiny_lateral.vx, tiny_lateral.vy, tiny_lateral.wz}, lateral_boundary);
    check(
      tiny_lateral.vx < 0 && tiny_wheels.steering[0] > 0,
      "conditioning preserves a tiny component that selects the lateral steering branch");
    Input alignment = input;
    alignment.path = {{0, 0, .03}};
    alignment.goal = {0, 0, .03};
    alignment.alignment = Velocity{0, 1, 0};
    auto aligned_request = Controller(c).compute(alignment);
    check(
      aligned_request.status == Status::Ok && aligned_request.command.velocity.vy > 0,
      "stopped alignment retains a feasible steering intent");
    check(
      Controller(c, {std::make_shared<Reject>()}).compute(alignment).status == Status::NoSolution,
      "explicit alignment cannot bypass injected hard rejection");
    Input cross_recovery;
    cross_recovery.state.generator.valid = true;
    cross_recovery.state.pose = {-.019, .2, .009};
    cross_recovery.state.steering.fill(swerve_chassis_core::pi / 2);
    cross_recovery.state.generator.command.steering = cross_recovery.state.steering;
    cross_recovery.path = {{0, .2, 0}, {0, 1.2, 0}};
    cross_recovery.goal = cross_recovery.path.back();
    const auto correction = Controller(c).compute(cross_recovery);
    check(
      correction.status == Status::Ok && correction.command.velocity.vx > .001,
      "small pose error with a significant steering correction must retain recovery intent");
    check_steering_recovery();
    Input lagged_branch;
    lagged_branch.state.generator.valid = true;
    lagged_branch.state.pose = {0, 0, 1.60};
    const auto old_branch =
      swerve_chassis_core::inverse(c.geometry, {std::cos(1.60), -std::sin(1.60), .2618});
    lagged_branch.state.steering = old_branch.steering;
    lagged_branch.state.generator.command.steering = old_branch.steering;
    lagged_branch.path = {{.03, 0, 1.65}, {3, 0, 2.42754}};
    lagged_branch.goal = lagged_branch.path.back();
    lagged_branch.goal_active = false;
    Controller branch_controller(c);
    const auto transition = branch_controller.compute(lagged_branch);
    check(
      transition.status == Status::Ok && transition.branch_phase != 0,
      "cropping past a representation boundary cannot hide a measured branch mismatch");
    Controller handoff(c);
    auto handoff_input = lagged_branch;
    auto handoff_result = handoff.compute(handoff_input);
    if (handoff_result.branch_phase == 1) {
      handoff_input.state.pose.yaw = handoff_result.motion_reference->goal.yaw;
      handoff_result = handoff.compute(handoff_input);
    }
    check(handoff_result.branch_phase == 2, "handoff reaches wheel alignment");
    auto intent = *handoff_result.motion_reference->alignment;
    auto wheels = swerve_chassis_core::inverse(c.geometry, {intent.vx, intent.vy, intent.wz});
    handoff_input.state.steering = wheels.steering;
    handoff_input.state.generator.command.steering = wheels.steering;
    handoff_result = handoff.compute(handoff_input);
    check(handoff_result.branch_phase == 3, "aligned handoff departs");
    handoff_input.state.pose = handoff_result.motion_reference->goal;
    handoff_result = handoff.compute(handoff_input);
    check(
      handoff_result.completed_transition && handoff_result.branch_phase == 0,
      "geometric branch completion does not request path-yaw settling");
    handoff_result = handoff.compute(handoff_input);
    check(
      handoff_result.status == Status::Ok && handoff_result.branch_phase == 0 &&
        std::hypot(handoff_result.command.velocity.vx, handoff_result.command.velocity.vy) +
            std::abs(handoff_result.command.velocity.wz) >
          1e-4,
      "spin wheel configuration must resume ordinary tracking before a new branch event");
    auto canceled_branch = lagged_branch;
    canceled_branch.path.clear();
    check(
      branch_controller.compute(canceled_branch).status == Status::InvalidInput,
      "retained transition cannot replace an invalid or canceled caller route");
    Input idle = input;
    idle.goal_active = false;
    idle.state.steering.fill(.07);
    idle.state.generator.command.steering.fill(.07);
    check(
      Controller(c).compute(idle).command.velocity.vx > 0,
      "zero request cannot impersonate a paused presteering reference");
    Trajectory on_path, shortcut;
    on_path.states = {lateral.state, lateral.state};
    on_path.states.back().pose = {0, .05, 0};
    on_path.controls = {{0, .5, 0}};
    shortcut = on_path;
    shortcut.states.back().pose = {.08, .07, 0};
    std::vector<double> costs(2, 0);
    tracking_critics().front()->score({lateral, c}, {on_path, shortcut}, costs);
    check(
      std::isfinite(costs[0]) && std::isfinite(costs[1]) && costs[1] > costs[0] + 5,
      "tracking slack is finite but shortcuts remain expensive");
    Input recovery = input;
    recovery.state.pose.yaw = -.15;
    auto recovered = Controller(c).compute(recovery);
    check(recovered.status == Status::Ok, "heading deviation retains recovery candidates");
    Input moving = input;
    moving.state.requested = moving.state.velocity = {.3, 0, 0};
    moving.state.wheel_speeds.fill(3);
    moving.state.generator.command.speed.fill(3);
    auto brake = Controller(c, {std::make_shared<BrakeOnly>()}).compute(moving);
    check(
      brake.status == Status::Ok && brake.braking_selected && brake.command.velocity.vx<.3 &&
      brake.command.velocity.vx>.25,
      "fresh validated brake preserves request slew");
    Controller rejecting(c, {std::make_shared<Reject>()});
    auto rejected = rejecting.compute(input);
    check(
      rejected.status == Status::NoSolution && rejected.diagnostics.critic_rejected == c.samples,
      "no solution reports critic rejection counts");
    auto exception = Controller(c, {std::make_shared<ThrowingCritic>()}).compute(input);
    check(
      exception.status == Status::NoSolution && exception.diagnostics.critic_errors == 1 &&
        exception.diagnostics.controller_errors == 0,
      "critic exceptions are distinguished from controller errors");
    auto extreme = input;
    extreme.path = {
      {std::numeric_limits<double>::max(), 0, 0}, {-std::numeric_limits<double>::max(), 0, 0}};
    check(
      controller.compute(extreme).status == Status::InvalidInput,
      "overflowing reference arc length is rejected");
    auto invalid_snapshot = state;
    invalid_snapshot.generator.valid = false;
    check(
      model.rollout(invalid_snapshot, {{.2, 0, 0}}).rejection == Rejection::InvalidState,
      "model rejection identifies invalid snapshots");
    c.max_speed = 0;
    Controller stopped(c);
    check(stopped.compute(input).command.velocity.vx == 0, "zero speed limit");
    c.temperature = 0;
    bool threw = false;
    try {
      Controller invalid(c);
    } catch (const std::invalid_argument &) {
      threw = true;
    }
    check(threw, "config validation");
    std::cout << "core tests passed\n";
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
