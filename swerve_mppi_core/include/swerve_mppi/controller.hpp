// Copyright 2026 zz990099
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <memory>
#include <optional>
#include <random>
#include <vector>

#include "swerve_mppi/critic.hpp"
#include "swerve_mppi/model.hpp"

namespace swerve_mppi
{
class Controller
{
public:
  explicit Controller(Config config = {}, Critics critics = tracking_critics());
  Result compute(const Input & input);
  bool retime(const Input & input, double dt, Result & result);
  void reset();

private:
  Trajectory conditioned_rollout(
    const State & state, std::vector<Velocity> controls, double dt) const;
  void clear_optimization();
  Result compute_tracking(const Input & input);
  struct BranchEvent
  {
    Pose origin, exit;
    Velocity alignment;
    int phase = 2;
  };
  std::optional<BranchEvent> branch_;
  bool tracking_start_ = false;
  bool has_translated_ = false;
  std::vector<Velocity> seed(
    const Input & input, const ReferenceProfile & reference,
    const std::optional<Velocity> & intent = {}, bool geometric_heading = false) const;
  struct RolloutWorker;
  std::shared_ptr<RolloutWorker> worker_;
  Config config_;
  Critics critics_;
  Model model_;
  std::mt19937 random_;
  std::normal_distribution<double> normal_{0, 1};
  std::vector<Velocity> warm_;
  double warm_elapsed_ = 0;
  std::optional<Velocity> reorientation_;
};
}  // namespace swerve_mppi
