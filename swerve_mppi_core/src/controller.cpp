// Copyright 2026 zz990099
// SPDX-License-Identifier: Apache-2.0

#include "swerve_mppi/controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <future>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <system_error>
#include <thread>

#include "swerve_mppi/path.hpp"
#include "swerve_mppi/reference.hpp"

namespace swerve_mppi
{
namespace
{
bool finite(Velocity v)
{
  return std::isfinite(v.vx) && std::isfinite(v.vy) && std::isfinite(v.wz);
}
bool finite(Pose p) {return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.yaw);}
Velocity feedback_request(
  const Config & config, const State & state, const PathMatch & match, double speed, Velocity unit)
{
  const double ex = config.cross_gain * (match.pose.x - state.pose.x);
  const double ey = config.cross_gain * (match.pose.y - state.pose.y);
  return {
    speed * unit.vx + std::cos(state.pose.yaw) * ex + std::sin(state.pose.yaw) * ey,
    speed * unit.vy - std::sin(state.pose.yaw) * ex + std::cos(state.pose.yaw) * ey,
    speed * unit.wz};
}
void apply_reference(Input & input, const MotionReference & reference)
{
  input.path = reference.path;
  input.goal = reference.goal;
  input.goal_active = reference.goal_active;
  input.preview_reaches_goal = false;
  input.speed_preview = {};
  input.alignment = reference.alignment;
  input.precise_heading = reference.precise_heading;
  input.departure = reference.departure;
}
bool terminal_hold_requested(const Config & config, const Input & input)
{
  if (
    !input.allow_terminal_hold || !input.goal_active || !input.reaches_goal() ||
    input.precise_heading || input.alignment || input.departure ||
    !input.goal_tolerance.contains(input.state.pose, input.goal))
  {
    return false;
  }
  const PathView path(input.path);
  return path.length() - path.start_match(input.state.pose).arc <=
         std::max(config.goal_heading_activation_distance, input.goal_tolerance.position);
}
double terminal_yaw_request(const Config & config, const Input & input, double predicted_yaw)
{
  if (!input.goal_active || !input.reaches_goal()) {return 0;}
  PathView path(input.path);
  const double start_remaining = path.length() - path.start_match(input.state.pose).arc;
  if (start_remaining > config.goal_heading_activation_distance) {return 0;}
  return 2.5 * wrap_angle(input.goal.yaw - predicted_yaw);
}
bool stable_nominal(
  const Config & config, const State & state, const PathMatch & match, double speed,
  Velocity nominal, Velocity feedback)
{
  if (speed <= .01 || match.error >= .02) {return false;}
  const auto a = swerve_chassis_core::inverse(
    config.geometry, {nominal.vx, nominal.vy, nominal.wz}, state.generator.command.steering);
  const auto b = swerve_chassis_core::inverse(
    config.geometry, {feedback.vx, feedback.vy, feedback.wz}, state.generator.command.steering);
  for (std::size_t w = 0; w < 4; ++w) {
    if (
      std::abs(std::remainder(a.steering[w] - b.steering[w], swerve_chassis_core::pi)) >
      .5 * config.limits.tracking_tolerance)
    {
      return false;
    }
  }
  return true;
}
}  // namespace
// One bounded handoff per batch. The calling thread handles the other half.
// No state, input or trace references may survive the completion barrier.
struct Controller::RolloutWorker
{
  std::mutex mutex;
  std::condition_variable ready;
  std::packaged_task<void()> job;
  bool stopping = false;
  std::thread thread;

  RolloutWorker()
  : thread(&RolloutWorker::loop, this)
  {
  }
  void loop()
  {
    std::unique_lock<std::mutex> lock(mutex);
    for (;; ) {
      ready.wait(lock, [this]() {return stopping || job.valid();});
      if (stopping) {return;}
      auto task = std::move(job);
      task();
      ready.notify_all();
    }
  }
  ~RolloutWorker()
  {
    {
      std::lock_guard<std::mutex> lock(mutex);
      stopping = true;
    }
    ready.notify_all();
    thread.join();
  }
  template<class Evaluate>
  void run(const Evaluate & evaluate, std::size_t size)
  {
    const auto middle = size / 2;
    std::packaged_task<void()> task([&]() {evaluate(middle, size);});
    auto done = task.get_future();
    {
      std::unique_lock<std::mutex> lock(mutex);
      // Copies of a controller may share this worker. Do not replace a
      // submitted batch before the worker has claimed it.
      ready.wait(lock, [this]() {return !job.valid();});
      job = std::move(task);
    }
    ready.notify_all();
    try {
      evaluate(0, middle);
    } catch (...) {
      done.wait();
      throw;
    }
    done.get();
  }
};

Controller::Controller(Config config, Critics critics)
: config_(config), critics_(std::move(critics)), model_(config), random_(config.seed)
{
  if (critics_.empty() || std::any_of(critics_.begin(), critics_.end(), [](const auto & p) {
      return !p;
      }))
  {
    throw std::invalid_argument("at least one non-null critic is required");
  }
  if (config_.samples >= 8) {
    try {
      worker_ = std::make_shared<RolloutWorker>();
    } catch (const std::system_error & error) {
      if (error.code() != std::errc::resource_unavailable_try_again) {throw;}
      // A constrained host can still evaluate the full batch serially.
    }
  }
}
void Controller::clear_optimization()
{
  warm_.clear();
  warm_elapsed_ = 0;
  reorientation_.reset();
  random_.seed(config_.seed);
  normal_.reset();
}
void Controller::reset()
{
  clear_optimization();
  branch_.reset();
  tracking_start_ = false;
  has_translated_ = false;
}
std::vector<Velocity> Controller::seed(
  const Input & input, const ReferenceProfile & reference, const std::optional<Velocity> & intent,
  bool geometric_heading) const
{
  State s = input.state;
  PathView path(input.path);
  double progress = path.start_match(s.pose).arc;
  const auto initial_heading = geometric_heading ? reference.heading(progress,
      input.reaches_goal()) :
    ReferenceProfile::HeadingPreference{};
  const bool turn_first =
    !has_translated_ &&
    prefers_heading_alignment(
      initial_heading.strength, match_geometric_heading(s.pose.yaw, initial_heading.yaw, config_),
      path.next_corner(progress) - progress, config_);
  std::vector<Velocity> out;
  out.reserve(config_.horizon);
  bool initial_intent = true;
  for (std::size_t i = 0; i < config_.horizon; ++i) {
    auto m = path.match_ordered(
      s.pose, progress,
      std::min(path.length(), progress + config_.max_speed * config_.model_dt * 1.5 + .02));
    progress = m.arc;
    double corner = path.next_corner(progress);
    if (
      corner < path.length() - 1e-5 && distance(s.pose, path.at(corner)) < .005 &&
      std::hypot(s.velocity.vx, s.velocity.vy) < .04)
    {
      progress = corner;
      m = path.match(s.pose, progress, progress + .05);
    }
    const double speed = reference.speed(progress);
    const auto unit = reference.unit(progress, s.pose.yaw);
    Velocity desired = feedback_request(config_, s, m, speed, unit);
    if (geometric_heading) {
      const auto heading = reference.heading(progress, input.reaches_goal());
      const auto match = match_geometric_heading(s.pose.yaw, heading.yaw, config_);
      const double yaw_rate =
        heading.strength *
        (speed * heading.curvature +
        std::clamp(1.5 * match.error, -config_.max_yaw_rate, config_.max_yaw_rate));
      if (turn_first) {
        desired = {0, 0, yaw_rate};
      } else {
        desired.wz = yaw_rate;
      }
    }
    const double terminal_wz = terminal_yaw_request(config_, input, s.pose.yaw);
    if (std::abs(terminal_wz) > 1e-9) {
      const double ex = config_.cross_gain * (input.goal.x - s.pose.x);
      const double ey = config_.cross_gain * (input.goal.y - s.pose.y);
      desired = {
        std::cos(s.pose.yaw) * ex + std::sin(s.pose.yaw) * ey,
        -std::sin(s.pose.yaw) * ex + std::cos(s.pose.yaw) * ey, terminal_wz};
    }
    // Filter only corrections smaller than the wheel tracking tolerance.
    // A fixed 2 cm pose gate can hide a large steering correction at low speed.
    bool stopped = true;
    for (double v : s.wheel_speeds) {
      stopped &= std::abs(v) < config_.limits.stopped_speed;
    }
    const auto nominal_unit = reference.unit(progress, s.pose.yaw);
    Velocity nominal{speed * nominal_unit.vx, speed * nominal_unit.vy, speed * nominal_unit.wz};
    if (!geometric_heading && stopped && stable_nominal(config_, s, m, speed, nominal, desired)) {
      desired = nominal;
    }
    if (!stopped) {initial_intent = false;}
    if (intent && stopped && initial_intent) {
      const auto target = swerve_chassis_core::inverse(
        config_.geometry, {intent->vx, intent->vy, intent->wz}, s.generator.command.steering);
      bool aligning = false;
      for (std::size_t w = 0; w < 4; ++w) {
        aligning |=
          std::abs(target.steering[w] - s.steering[w]) > .8 * config_.limits.tracking_tolerance;
      }
      if (aligning) {desired = *intent;}
    }
    if (input.departure) {
      desired = {
        speed * input.departure->vx, speed * input.departure->vy, speed * input.departure->wz};
    }
    auto v = model_.condition(
      desired, s.requested, s.generator.command.steering, i ? config_.model_dt : input.dt);
    out.push_back(v);
    auto next = model_.rollout(s, {v});
    if (next.valid) {s = next.states.back();}
  }
  return out;
}
Result Controller::compute(const Input & source)
{
  const auto begin = std::chrono::steady_clock::now();
  // Validate the caller's reference before a retained maneuver can replace it.
  // In particular, a canceled/empty route must not execute stale alignment.
  if (
    source.path.empty() || source.path.size() > 4096 || !model_.valid(source.state) ||
    !finite(source.state.velocity) || !finite(source.goal) || !source.goal_tolerance.valid() ||
    (source.alignment && !finite(*source.alignment)) ||
    (source.departure && !finite(*source.departure)) || !std::isfinite(source.dt) ||
    source.dt <= 0 || source.dt > 1 ||
    std::any_of(source.path.begin(), source.path.end(), [](Pose p) {return !finite(p);}) ||
    !std::isfinite(PathView(source.path).length()))
  {
    return compute_tracking(source);
  }
  // A steering mismatch during final yaw correction is not a new path
  // branch. Starting a chord here would repeatedly interrupt the turn.
  if (
    terminal_hold_requested(config_, source) ||
    std::abs(terminal_yaw_request(config_, source, source.state.pose.yaw)) > 1e-9)
  {
    branch_.reset();
    return compute_tracking(source);
  }
  Input input = source;
  if (std::hypot(source.state.velocity.vx, source.state.velocity.vy) > .04) {
    tracking_start_ = false;
  }
  bool stopped = true;
  for (double v : source.state.wheel_speeds) {
    stopped &= std::abs(v) < config_.limits.stopped_speed;
  }
  // Branch events are short, ordered maneuvers in the same continuous twist
  // space. Their location and exit are held until measured completion.
  if (
    !branch_ && !tracking_start_ && stopped && !source.path.empty() && source.path.size() <= 4096 &&
    model_.valid(source.state) &&
    std::all_of(source.path.begin(), source.path.end(), [](Pose p) {return finite(p);}))
  {
    try {
      PathView path(source.path);
      const auto match = path.start_match(source.state.pose);
      ReferenceProfile reference(
        source.path, config_, source.speed_preview, match.arc, source.dt, &source.state);
      const auto desired_unit = reference.unit(match.arc, source.state.pose.yaw);
      const auto actual_unit = desired_unit;
      const double speed = reference.speed(match.arc);
      const Velocity nominal{
        speed * desired_unit.vx, speed * desired_unit.vy, speed * desired_unit.wz};
      auto feedback = feedback_request(config_, source.state, match, speed, actual_unit);
      if (stable_nominal(config_, source.state, match, speed, nominal, feedback)) {
        feedback = nominal;
      }
      const auto nominal_wheels = swerve_chassis_core::inverse(
        config_.geometry, {nominal.vx, nominal.vy, nominal.wz}, source.state.steering);
      const auto feedback_wheels = swerve_chassis_core::inverse(
        config_.geometry, {feedback.vx, feedback.vy, feedback.wz}, source.state.steering);
      bool current_branch = false;
      for (std::size_t w = 0; w < 4; ++w) {
        current_branch |= std::abs(nominal_wheels.steering[w] - source.state.steering[w]) >
          swerve_chassis_core::pi / 2 ||
          std::abs(nominal_wheels.steering[w] - feedback_wheels.steering[w]) >
          swerve_chassis_core::pi / 2;
      }
      double boundary = reference.next_branch(match.arc);
      if (current_branch && (boundary < 0 || boundary > .10)) {boundary = 0;}
      // On tight curves the wheels can already be stopped a horizon before
      // the wrap. Allow an earlier chord only within the ordered recovery
      // window and subject to the same corridor and mandatory-corner checks.
      const double preview = speed * config_.model_dt * config_.horizon;
      const bool early =
        has_translated_ && boundary >= .10 && boundary <= preview &&
        preview <= PathView::recovery_window && boundary + .08 <= PathView::recovery_window;
      if (
        boundary >= 0 && (boundary < .10 || early) && match.error < 2 * config_.path_corridor &&
        speed > .01)
      {
        const double reach = early ? .08 : std::max(.08, boundary + .04);
        const double departure = std::min(path.length(), match.arc + boundary + reach);
        Pose exit = path.at(departure);
        const double dx = exit.x - source.state.pose.x, dy = exit.y - source.state.pose.y;
        const double length = std::hypot(dx, dy);
        Velocity intent{
          std::cos(source.state.pose.yaw) * dx + std::sin(source.state.pose.yaw) * dy,
          -std::sin(source.state.pose.yaw) * dx + std::cos(source.state.pose.yaw) * dy, 0};
        if (length > 1e-4) {
          intent.vx /= length;
          intent.vy /= length;
        }
        bool corridor = true;
        for (int i = 1; i <= 10; ++i) {
          const double u = i / 10.;
          Pose point{
            source.state.pose.x + u * dx, source.state.pose.y + u * dy, source.state.pose.yaw};
          corridor &=
            path.match(point, match.arc, departure).error < std::max(.025, match.error + .005);
        }
        if (corridor && length > .02 && path.next_corner(match.arc) >= departure) {
          Pose origin = source.state.pose;
          exit.yaw = origin.yaw;
          branch_ = BranchEvent{origin, exit, intent, 2};
          clear_optimization();
        }
      }
    } catch (...) {
      // Normal input validation and failure diagnostics remain authoritative.
    }
  }
  bool completed = false;
  if (branch_) {
    auto & event = *branch_;
    if (event.phase == 2 && stopped) {
      const auto target = swerve_chassis_core::inverse(
        config_.geometry, {event.alignment.vx, event.alignment.vy, event.alignment.wz},
        source.state.steering);
      bool aligned = true;
      for (std::size_t w = 0; w < 4; ++w) {
        aligned &= std::abs(target.steering[w] - source.state.steering[w]) <
          .8 * config_.limits.tracking_tolerance;
      }
      if (aligned) {
        event.origin = source.state.pose;
        event.exit.yaw = event.origin.yaw;
        event.phase = 3;
        clear_optimization();
      }
    }
    const double length = distance(event.origin, event.exit);
    const double dx = event.exit.x - event.origin.x, dy = event.exit.y - event.origin.y;
    const double px = source.state.pose.x - event.origin.x,
      py = source.state.pose.y - event.origin.y;
    const double along = length > 1e-6 ? (px * dx + py * dy) / length : length;
    const double cross = length > 1e-6 ? std::abs(px * dy - py * dx) / length : 0;
    if (event.phase == 3 && along >= length - .04 && cross < .06) {
      event.origin = source.state.pose;
      event.phase = 4;
      clear_optimization();
    }
    if (event.phase == 4) {
      // The geometric path has no body-yaw handoff. Prevent the completed
      // steering branch from being rediscovered until translation resumes.
      tracking_start_ = true;
      branch_.reset();
      clear_optimization();
      completed = true;
    }
  }
  std::optional<MotionReference> motion;
  const int phase = branch_ ? branch_->phase : 0;
  if (branch_) {
    const auto & event = *branch_;
    motion.emplace();
    motion->path = {event.origin};
    motion->goal = event.origin;
    if (phase == 3) {
      motion->path.push_back(event.exit);
      motion->goal = event.exit;
      motion->goal_active = false;
      motion->departure = event.alignment;
    } else {
      motion->alignment = event.alignment;
    }
    apply_reference(input, *motion);
  }
  auto result = compute_tracking(input);
  result.branch_phase = phase;
  result.completed_transition = completed;
  result.motion_reference = std::move(motion);
  result.compute_ms =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
  return result;
}
Trajectory Controller::conditioned_rollout(
  const State & state, std::vector<Velocity> controls, double dt) const
{
  auto previous = state.requested;
  auto steering = state.generator.command.steering;
  for (std::size_t i = 0; i < controls.size(); ++i) {
    controls[i] = model_.condition(controls[i], previous, steering, i ? config_.model_dt : dt);
    const auto & u = controls[i];
    steering =
      swerve_chassis_core::inverse(config_.geometry, {u.vx, u.vy, u.wz}, steering).steering;
    previous = u;
  }
  return model_.rollout(state, controls);
}
Result Controller::compute_tracking(const Input & input)
{
  const auto begin = std::chrono::steady_clock::now();
  Result result;
  auto finish = [&]() {
      result.compute_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
      return result;
    };
  if (
    input.path.empty() || input.path.size() > 4096 || !model_.valid(input.state) ||
    !finite(input.state.velocity) || !finite(input.goal) || !input.goal_tolerance.valid() ||
    (input.alignment && !finite(*input.alignment)) ||
    (input.departure && !finite(*input.departure)) || !std::isfinite(input.dt) || input.dt <= 0 ||
    input.dt > 1 ||
    std::any_of(input.path.begin(), input.path.end(), [](Pose p) {return !finite(p);}) ||
    !std::isfinite(PathView(input.path).length()))
  {
    result.diagnostics.invalid_input = 1;
    reset();
    return finish();
  }
  warm_elapsed_ += input.dt;
  if (!warm_.empty()) {
    auto shift = warm_elapsed_ >= warm_.size() * config_.model_dt ?
      warm_.size() :
      static_cast<std::size_t>(warm_elapsed_ / config_.model_dt);
    if (shift) {
      warm_.erase(warm_.begin(), warm_.begin() + shift);
      warm_.resize(config_.horizon, warm_.empty() ? Velocity{} : warm_.back());
      warm_elapsed_ -= shift * config_.model_dt;
    }
  } else {
    warm_elapsed_ = 0;
  }
  std::unique_ptr<ReferenceProfile> reference;
  std::vector<TrackingCost> breakdown;
  CriticContext context{input, config_, nullptr, &breakdown};
  const bool terminal = input.goal_active && input.reaches_goal();
  const bool terminal_hold = terminal_hold_requested(config_, input);
  const double noise_scale =
    terminal ? std::clamp(
                 std::max(
                   distance(input.state.pose, input.goal) / config_.approach_distance,
                   std::abs(wrap_angle(input.state.pose.yaw - input.goal.yaw)) / 0.5),
                 0.02, 1.0) :
    1.0;
  double best = std::numeric_limits<double>::infinity();
  std::vector<Velocity> selected;
  Trajectory selected_trace;
  try {
    const PathView path(input.path);
    const double reference_arc = path.start_match(input.state.pose).arc;
    reference = std::make_unique<ReferenceProfile>(
      input.path, config_, input.speed_preview, reference_arc, input.dt, &input.state);
    context.reference = reference.get();
    bool wheels_stopped = true;
    for (double v : input.state.wheel_speeds) {
      wheels_stopped &= std::abs(v) < config_.limits.stopped_speed;
    }
    const auto initial_heading = reference->heading(reference_arc, input.reaches_goal());
    const auto initial_match =
      match_geometric_heading(input.state.pose.yaw, initial_heading.yaw, config_);
    // Once moving, keep the geometric yaw proposal and its soft cost,
    // but do not restart turn-first at every stop on an outgoing leg.
    const bool offer_heading_alignment =
      !has_translated_ && !input.alignment && !input.departure && !terminal_hold &&
      prefers_heading_alignment(
        initial_heading.strength, initial_match, path.next_corner(reference_arc) - reference_arc,
        config_);
    // Small translations can occur during initial body alignment. Latch
    // normal tracking only once that proposal is no longer needed.
    if (
      !offer_heading_alignment && !input.alignment && !input.departure &&
      std::hypot(input.state.velocity.vx, input.state.velocity.vy) > .04)
    {
      has_translated_ = true;
    }
    if (input.departure || terminal_hold || offer_heading_alignment) {reorientation_.reset();}
    if (reorientation_) {
      const auto target = swerve_chassis_core::inverse(
        config_.geometry, {reorientation_->vx, reorientation_->vy, reorientation_->wz},
        input.state.steering);
      bool aligned = true;
      for (std::size_t w = 0; w < 4; ++w) {
        aligned &= std::abs(target.steering[w] - input.state.steering[w]) <
          .8 * config_.limits.tracking_tolerance;
      }
      if (aligned || !wheels_stopped) {
        reorientation_.reset();
        warm_.clear();
        warm_elapsed_ = 0;
      }
    }
    if (
      wheels_stopped && !reorientation_ && !input.departure && !terminal_hold &&
      !offer_heading_alignment)
    {
      const auto match = PathView(input.path).start_match(input.state.pose);
      const double speed = reference->speed(match.arc);
      const auto nominal_unit = reference->unit(match.arc, input.state.pose.yaw);
      const auto actual_unit = nominal_unit;
      const Velocity nominal{
        speed * nominal_unit.vx, speed * nominal_unit.vy, speed * nominal_unit.wz};
      const auto feedback = feedback_request(config_, input.state, match, speed, actual_unit);
      const bool nominal_start =
        stable_nominal(config_, input.state, match, speed, nominal, feedback);
      auto unit = reference->unit(match.arc, input.state.pose.yaw);
      const double branch = reference->next_branch(match.arc);
      if (branch >= 0 && branch < .10 && match.error < config_.path_corridor) {
        // Stop before a representation boundary, then select its outgoing
        // branch. Reusing the incoming tangent has no way to release the stop.
        const double departure = std::min(PathView(input.path).length(), match.arc + branch + .06);
        unit = reference->unit(departure, input.state.pose.yaw);
      }
      Velocity intent{speed * unit.vx, speed * unit.vy, speed * unit.wz};
      const double terminal_wz = terminal_yaw_request(config_, input, input.state.pose.yaw);
      if (std::abs(terminal_wz) > 1e-9) {
        const double ex = config_.cross_gain * (input.goal.x - input.state.pose.x);
        const double ey = config_.cross_gain * (input.goal.y - input.state.pose.y);
        intent = {
          std::cos(input.state.pose.yaw) * ex + std::sin(input.state.pose.yaw) * ey,
          -std::sin(input.state.pose.yaw) * ex + std::cos(input.state.pose.yaw) * ey, terminal_wz};
      }
      if (!nominal_start) {
        // Reorientation must preserve the same recovery direction as the
        // feedback seed. Latching only the tangent while off the path makes
        // alignment and cross-track correction request opposite branches.
        const double ex = config_.cross_gain * (match.pose.x - input.state.pose.x);
        const double ey = config_.cross_gain * (match.pose.y - input.state.pose.y);
        intent.vx += std::cos(input.state.pose.yaw) * ex + std::sin(input.state.pose.yaw) * ey;
        intent.vy += -std::sin(input.state.pose.yaw) * ex + std::cos(input.state.pose.yaw) * ey;
        intent = model_.project(intent);
      }
      if (std::hypot(intent.vx, intent.vy) + std::abs(intent.wz) > .01) {
        const auto target = swerve_chassis_core::inverse(
          config_.geometry, {intent.vx, intent.vy, intent.wz}, input.state.steering);
        for (std::size_t w = 0; w < 4; ++w) {
          if (
            std::abs(target.steering[w] - input.state.steering[w]) >
            config_.limits.tracking_tolerance)
          {
            reorientation_ = intent;
          }
        }
      }
    }
    context.initial_intent =
      input.alignment ?
      &*input.alignment :
      (input.departure ? &*input.departure : (reorientation_ ? &*reorientation_ : nullptr));
    context.has_translated = has_translated_;
    context.alignment_only = input.alignment.has_value();
    for (auto & critic : critics_) {
      try {
        critic->prepare(context);
      } catch (...) {
        ++result.diagnostics.critic_errors;
        throw;
      }
    }
    auto fresh = terminal_hold ? std::vector<Velocity>(config_.horizon) :
      seed(input, *reference, reorientation_);
    const bool heading_proposal_enabled =
      config_.samples >= 6 && config_.geometric_heading_weight > 0 && !input.alignment &&
      !input.departure && !reorientation_ && !terminal_hold && path.length() > 1e-8;
    const auto heading_proposal =
      heading_proposal_enabled ? seed(input, *reference, {}, true) : std::vector<Velocity>{};
    if (input.alignment) {
      const auto target = swerve_chassis_core::inverse(
        config_.geometry, {input.alignment->vx, input.alignment->vy, input.alignment->wz},
        input.state.steering);
      double peak = 1e-9;
      for (double v : target.speed) {
        peak = std::max(peak, std::abs(v));
      }
      const double scale = .5 * config_.limits.stopped_speed / peak;
      fresh.assign(
        config_.horizon,
        {scale * input.alignment->vx, scale * input.alignment->vy, scale * input.alignment->wz});
    }
    result.reference_speed = reference->speed(reference_arc);
    result.reference_limit = reference->limiting_reason(reference_arc);
    const auto heading = reference->heading(reference_arc, input.reaches_goal());
    result.geometric_heading = heading.yaw;
    result.geometric_heading_strength = heading.strength;
    result.branch_distance = reference->next_branch(reference_arc);
    const auto initial_intent = swerve_chassis_core::inverse(
      config_.geometry, {fresh.front().vx, fresh.front().vy, fresh.front().wz},
      input.state.steering);
    bool stopped = true;
    for (double v : input.state.wheel_speeds) {
      stopped &= std::abs(v) < config_.limits.stopped_speed;
    }
    for (std::size_t w = 0; w < 4; ++w) {
      result.presteering |=
        stopped && std::abs(initial_intent.steering[w] - input.state.steering[w]) >
        config_.limits.tracking_tolerance;
    }
    result.reorientation_active = reorientation_.has_value();
    auto intent = swerve_chassis_core::inverse(
      config_.geometry, {fresh[0].vx, fresh[0].vy, fresh[0].wz},
      input.state.generator.command.steering);
    double alignment = 1;
    for (std::size_t i = 0; i < 4; ++i) {
      alignment =
        std::min(alignment, std::max(0., std::cos(intent.steering[i] - input.state.steering[i])));
    }
    alignment *= alignment;
    result.noise_scale = noise_scale * alignment;
    bool rotation_only = PathView(input.path).length() < 1e-6;
    const bool hold_rotation_position =
      !input.alignment && rotation_only &&
      std::abs(wrap_angle(input.goal.yaw - input.state.pose.yaw)) > .02;
    auto mean = !terminal_hold && !input.alignment && !input.departure && !reorientation_ &&
      warm_.size() == config_.horizon ?
      warm_ :
      fresh;
    auto score = [&](const std::vector<Trajectory> & traces) {
        std::vector<double> costs(traces.size(), 0);
        std::vector<Rejection> rejected(traces.size(), Rejection::None);
        for (std::size_t i = 0; i < traces.size(); ++i) {
          if (!traces[i].valid) {
            rejected[i] = traces[i].rejection;
            costs[i] = std::numeric_limits<double>::infinity();
          }
        }
        for (const auto & critic : critics_) {
          try {
            critic->score(context, traces, costs);
            if (costs.size() != traces.size()) {
              throw std::runtime_error("critic changed batch size");
            }
          } catch (...) {
            ++result.diagnostics.critic_errors;
            throw;
          }
          for (std::size_t i = 0; i < traces.size(); ++i) {
            if (!std::isfinite(costs[i]) && rejected[i] == Rejection::None) {
              rejected[i] = critic->rejection_reason();
            }
          }
        }
        for (std::size_t i = 0; i < traces.size(); ++i) {
        // A later custom critic must not revive a rejected candidate.
          if (!traces[i].valid || rejected[i] != Rejection::None) {
            costs[i] = std::numeric_limits<double>::infinity();
          }
          switch (rejected[i]) {
            case Rejection::InvalidState:
              ++result.diagnostics.invalid_state;
              break;
            case Rejection::InvalidControl:
              ++result.diagnostics.invalid_control;
              break;
            case Rejection::ActuatorResidual:
              ++result.diagnostics.actuator_residual;
              break;
            case Rejection::GeneratorError:
              ++result.diagnostics.generator_error;
              break;
            case Rejection::Collision:
              ++result.diagnostics.collision_rejected;
              break;
            case Rejection::Critic:
              ++result.diagnostics.critic_rejected;
              break;
            case Rejection::None:
              break;
          }
        }
        result.evaluated += traces.size();
        return costs;
      };
    for (std::size_t iteration = 0; iteration < config_.iterations; ++iteration) {
      std::vector<std::vector<Velocity>> proposals;
      proposals.reserve(config_.samples);
      for (std::size_t k = 0; k < config_.samples; ++k) {
        auto candidate = k == 1 ? fresh : mean;
        // Always regenerate a slew-limited brake from this cycle's state. It
        // goes through the same rollout and collision checks as every sample.
        if (k == 2) {candidate.assign(config_.horizon, {});}
        // A short validated departure can make progress without committing
        // the entire horizon through another steering event. It is scored
        // alongside the full seed and brake, never forced onto the executor.
        if (k == 3) {
          for (auto & u : candidate) {
            u.vx *= .7;
            u.vy *= .7;
            u.wz *= .7;
          }
        }
        if (k == 4) {
          candidate = fresh;
          for (std::size_t i = std::min<std::size_t>(5, candidate.size()); i < candidate.size();
            ++i)
          {
            candidate[i] = {};
          }
        }
        // One deterministic proposal makes sustained yaw correction reachable
        // with a small sample budget. The critic still selects the behavior;
        // this proposal uses the same conditioning, rollout and hard checks.
        if (k == 5 && heading_proposal_enabled) {candidate = heading_proposal;}
        Velocity noise;
        if (
          k >= (heading_proposal_enabled ? 6u : 5u) && !terminal_hold && !reorientation_ &&
          !input.alignment && !input.departure)
        {
          for (auto & u : candidate) {
            const double a = config_.noise_correlation, b = std::sqrt(1 - a * a);
            noise = {
              a * noise.vx + b * normal_(random_), a * noise.vy + b * normal_(random_),
              a * noise.wz + b * normal_(random_)};
            u = model_.project(
              {u.vx +
                (rotation_only ? 0 : config_.noise_linear) * noise_scale * alignment * noise.vx,
                u.vy +
                (rotation_only ? 0 : config_.noise_linear) * noise_scale * alignment * noise.vy,
                u.wz + config_.noise_angular * noise_scale * alignment * noise.wz});
          }
        }
        if (hold_rotation_position) {
          for (auto & u : candidate) {
            u.vx = 0;
            u.vy = 0;
          }
        }
        proposals.push_back(std::move(candidate));
      }
      // Keep RNG, custom critics and reductions in sample order. Only the
      // independent, read-only model evaluations run concurrently.
      std::vector<Trajectory> batch(proposals.size());
      auto evaluate = [&](std::size_t first, std::size_t last) {
          for (auto k = first; k < last; ++k) {
            batch[k] = conditioned_rollout(input.state, std::move(proposals[k]), input.dt);
          }
        };
      if (worker_) {
        worker_->run(evaluate, batch.size());
      } else {
        evaluate(0, batch.size());
      }
      const auto costs = score(batch);
      for (std::size_t k = 0; k < std::min<std::size_t>(5, batch.size()); ++k) {
        result.candidates[k] = {
          costs[k], std::isfinite(costs[k]),
          breakdown.size() == batch.size() ? breakdown[k] : TrackingCost{}};
      }
      const auto winner =
        static_cast<std::size_t>(std::min_element(costs.begin(), costs.end()) - costs.begin());
      if (!std::isfinite(costs[winner])) {break;}
      if (costs[winner] < best) {
        best = costs[winner];
        selected = batch[winner].controls;
        selected_trace = batch[winner];
        result.candidates[5] = {
          best, true, breakdown.size() == batch.size() ? breakdown[winner] : TrackingCost{}};
        result.braking_selected = winner == 2;
      }
      std::vector<Velocity> weighted(config_.horizon);
      double total = 0, squared = 0;
      for (std::size_t k = 0; k < batch.size(); ++k) {
        const double w = std::exp(-(costs[k] - costs[winner]) / config_.temperature);
        total += w;
        squared += w * w;
        if (w == 0) {continue;}
        for (std::size_t t = 0; t < weighted.size(); ++t) {
          weighted[t].vx += w * batch[k].controls[t].vx;
          weighted[t].vy += w * batch[k].controls[t].vy;
          weighted[t].wz += w * batch[k].controls[t].wz;
        }
      }
      result.effective_samples = total * total / squared;
      for (auto & u : weighted) {
        u = model_.project({u.vx / total, u.vy / total, u.wz / total});
      }
      std::vector<Trajectory> update{
        conditioned_rollout(input.state, std::move(weighted), input.dt)};
      weighted = update.front().controls;
      const double cost = score(update).front();
      if (cost <= best + .02) {
        best = cost;
        result.candidates[5] = {cost, true, breakdown.size() == 1 ? breakdown[0] : TrackingCost{}};
        selected = weighted;
        selected_trace = std::move(update.front());
        result.braking_selected = winner == 2 && result.effective_samples < 1 + 1e-9;
      }
      mean = cost <= costs[winner] + .02 ? weighted : batch[winner].controls;
    }
    if (!selected.empty() && !input.alignment && !input.departure && path.length() > 1e-6) {
      const auto unit = reference->unit(reference_arc, input.state.pose.yaw);
      result.longitudinal_request_speed =
        selected.front().vx * unit.vx + selected.front().vy * unit.vy;
    }
  } catch (...) {
    if (!result.diagnostics.critic_errors) {++result.diagnostics.controller_errors;}
    reset();
    result.status = Status::NoSolution;
    return finish();
  }
  if (selected.empty()) {
    reset();
    result.status = Status::NoSolution;
    return finish();
  }
  result.status = Status::Ok;
  result.command.velocity = selected.front();
  result.cost = best;
  for (const auto & s : selected_trace.states) {
    result.prediction.push_back(s.pose);
  }
  result.controls = selected;
  warm_ = std::move(selected);
  return finish();
}
// Publication intervals can be shorter than compute-start intervals when the
// preceding cycle took longer. Recondition the complete selected trajectory and
// re-run all hard checks before exposing an adjusted first request.
bool Controller::retime(const Input & input, double dt, Result & result)
{
  const auto begin = std::chrono::steady_clock::now();
  if (
    result.status != Status::Ok || result.controls.empty() || !std::isfinite(dt) || dt <= 0 ||
    dt > 1)
  {
    return false;
  }
  try {
    auto trace = conditioned_rollout(input.state, result.controls, dt);
    if (!trace.valid) {return false;}
    auto controls = trace.controls;
    auto timed = input;
    timed.dt = dt;
    if (result.motion_reference) {apply_reference(timed, *result.motion_reference);}
    const double reference_arc = PathView(timed.path).start_match(timed.state.pose).arc;
    ReferenceProfile reference(
      timed.path, config_, timed.speed_preview, reference_arc, dt, &timed.state);
    CriticContext context{timed, config_, &reference};
    context.initial_intent =
      timed.alignment ?
      &*timed.alignment :
      (timed.departure ? &*timed.departure : (reorientation_ ? &*reorientation_ : nullptr));
    context.has_translated = has_translated_;
    context.alignment_only = timed.alignment.has_value();
    std::vector<TrackingCost> breakdown;
    context.breakdown = &breakdown;
    std::vector<Trajectory> batch{trace};
    std::vector<double> costs{0};
    for (auto & critic : critics_) {
      critic->prepare(context);
      critic->score(context, batch, costs);
      if (costs.size() != 1 || !std::isfinite(costs[0])) {return false;}
    }
    result.command.velocity = controls.front();
    result.controls = controls;
    if (result.longitudinal_request_speed) {
      const auto unit = reference.unit(reference_arc, timed.state.pose.yaw);
      result.longitudinal_request_speed =
        controls.front().vx * unit.vx + controls.front().vy * unit.vy;
    }
    result.cost = costs.front();
    result.reference_speed = reference.speed(reference_arc);
    result.reference_limit = reference.limiting_reason(reference_arc);
    result.candidates[5] = {
      result.cost, true, breakdown.size() == 1 ? breakdown[0] : TrackingCost{}};
    result.prediction.clear();
    for (const auto & state : trace.states) {
      result.prediction.push_back(state.pose);
    }
    warm_ = std::move(controls);
    result.compute_ms +=
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
    return true;
  } catch (...) {
    return false;
  }
}
}  // namespace swerve_mppi
