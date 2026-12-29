// Copyright 2026 zz990099
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <mutex>
#include <optional>
#include <stdexcept>

#include "swerve_mppi/ordered_path.hpp"
#include "swerve_mppi/types.hpp"

namespace swerve_mppi_ros
{
// Preserve qualified lookup through this existing public header.
using namespace swerve_mppi;  // NOLINT(build/namespaces)
struct GoalTolerance : GoalPoseTolerance
{
  double linear_speed = 0.035, angular_speed = 0.035, settle = 0.3;
};
// Task completion belongs to the caller. No completion flag exists in core.
class GoalChecker
{
public:
  explicit GoalChecker(GoalTolerance tolerance = {})
  : t_(tolerance)
  {
    if (!t_.valid()) {throw std::invalid_argument("invalid goal pose tolerance");}
    for (double v : {t_.linear_speed, t_.angular_speed, t_.settle}) {
      if (!std::isfinite(v) || v <= 0) {throw std::invalid_argument("invalid goal tolerance");}}
  }
  void reset() {since_.reset();}
  bool reached(const State & state, const Pose & goal, double stamp)
  {
    bool inside = t_.contains(state.pose, goal) &&
      std::hypot(state.velocity.vx, state.velocity.vy) <= t_.linear_speed &&
      std::abs(state.velocity.wz) <= t_.angular_speed;
    if (!inside || !std::isfinite(stamp)) {
      reset();
      return false;
    }
    if (!since_ || stamp < *since_) {since_ = stamp;}
    return stamp - *since_ >= t_.settle;
  }

private:
  GoalTolerance t_;
  std::optional<double> since_;
};
using PathHandler = swerve_mppi::OrderedPath;
struct ChassisFeedback
{
  State state;
  bool fault = false, feedback_valid = false;
  double feedback_stamp = 0;
  std::optional<double> accepted_command_stamp;
};

// A control cycle owns a copy. New samples and faults can arrive during
// prediction without touching the controller's plan or optimization state.
class FeedbackBuffer
{
public:
  explicit FeedbackBuffer(const std::function<std::int64_t()> & clock)
  : clock_(clock)
  {
  }
  struct Snapshot
  {
    std::optional<ChassisFeedback> measured;
    std::int64_t state_stamp = 0, feedback_stamp = 0, clock_stamp = 0;
    std::chrono::steady_clock::time_point receipt{};
    std::uint64_t invalidations = 0, epoch = 0;
  };
  Snapshot read()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    observe_clock();
    return current_;
  }
  void invalidate()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    current_.measured.reset();
    ++current_.invalidations;
  }
  void update(
    const ChassisFeedback & sample, std::int64_t stamp, std::int64_t feedback_stamp,
    std::int64_t tolerance)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = observe_clock();
    if (stamp - now > tolerance || feedback_stamp - now > tolerance) {
      if (sample.fault) {
        current_.measured.reset();
        ++current_.invalidations;
      }
      return;
    }
    if (current_.measured && stamp <= current_.state_stamp) {return;}
    if (sample.fault || !sample.feedback_valid) {++current_.invalidations;}
    current_.measured = sample;
    current_.state_stamp = stamp;
    current_.feedback_stamp = feedback_stamp;
    current_.receipt = std::chrono::steady_clock::now();
  }

private:
  // Sample under the same lock on the control and callback paths. A
  // delayed lock acquisition must not look like a backwards clock jump.
  std::int64_t observe_clock()
  {
    const auto now = clock_();
    if (now < current_.clock_stamp) {
      ++current_.epoch;
      current_.measured.reset();
      ++current_.invalidations;
    }
    current_.clock_stamp = now;
    return now;
  }
  std::function<std::int64_t()> clock_;
  std::mutex mutex_;
  Snapshot current_;
};

inline std::optional<LongitudinalRequestSample> longitudinal_request_sample(
  const std::optional<LongitudinalRequestSample> & previous, std::optional<double> speed, double dt)
{
  if (!speed) {return std::nullopt;}
  if (previous && std::isfinite(dt) && dt >= 1e-6 && dt <= 1) {
    return LongitudinalRequestSample{*speed, (*speed - previous->speed) / dt, dt};
  }
  return LongitudinalRequestSample{*speed, std::nullopt, 0};
}

inline double command_interval(
  double now, double last_return, Velocity last_request, const ChassisFeedback & feedback)
{
  // Nav2 stamps cmd_vel after the plugin returns. Use the stamp echoed by the
  // chassis when it matches that request. Otherwise allow a clock tick for the handoff.
  const auto & accepted = feedback.state.requested;
  const bool confirmed = feedback.accepted_command_stamp &&
    *feedback.accepted_command_stamp >= last_return - 1e-9 &&
    accepted.vx == last_request.vx && accepted.vy == last_request.vy &&
    accepted.wz == last_request.wz;
  const double previous = confirmed ? *feedback.accepted_command_stamp : last_return + .005;
  return std::max(1e-6, now - previous);
}
}  // namespace swerve_mppi_ros
