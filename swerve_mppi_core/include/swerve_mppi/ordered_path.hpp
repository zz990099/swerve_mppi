// Copyright 2026 zz990099
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <algorithm>
#include <optional>
#include <utility>
#include <vector>

#include "swerve_mppi/path.hpp"

namespace swerve_mppi
{
// Ordered geometric progress shared by portable callers and the Nav2 adapter.
// Consecutive poses at the same position are collapsed: their intermediate yaw
// is not executable, while the last pose still supplies the terminal goal yaw.
class OrderedPath
{
public:
  void set(std::vector<Pose> path)
  {
    if (path.empty() || path.size() > 4096) {
      throw std::invalid_argument("empty or oversized path");
    }
    for (auto p : path) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.yaw)) {
        throw std::invalid_argument("invalid path");
      }
    }

    std::vector<Pose> geometry{path.front()};
    for (std::size_t i = 1; i < path.size(); ++i) {
      if (distance(geometry.back(), path[i]) < 1e-8) {
        geometry.back() = path[i];
      } else {
        geometry.push_back(path[i]);
      }
    }
    points_ = std::move(geometry);
    detached_ = false;
    progress_arc_ = 0;
    travel_budget_ = .03;
    previous_pose_.reset();
  }
  bool empty() const {return points_.empty();}
  bool goal_active(double terminal_distance = .5) const
  {
    return !empty() && remaining() <= terminal_distance;
  }
  bool tracking_goal_active(double terminal_distance = .5) const
  {
    return goal_active(terminal_distance);
  }
  double remaining() const {return empty() ? 0 : PathView(points_).length() - progress_arc_;}
  Pose goal() const {return points_.back();}
  Pose tracking_goal() const {return goal();}
  bool rotating() const {return false;}
  std::size_t section() const {return 0;}
  const std::vector<Pose> & section_points() const {return points_;}
  double progress_arc() const {return progress_arc_;}
  // A completed bounded steering maneuver may follow a short chord instead
  // of every sampled tangent. Rejoin only this section's nearby ordered arc;
  // never cross an unreached mandatory corner or a rotation section.
  void recover(const Pose & pose)
  {
    if (empty()) {return;}
    PathView view(points_);
    double hi = std::min(view.length(), progress_arc_ + PathView::recovery_window);
    const double corner = view.next_corner(progress_arc_);
    if (corner < view.length() - 1e-5 && distance(pose, view.at(corner)) > .015) {
      hi = std::min(hi, std::max(progress_arc_, corner - 1e-4));
    }
    const auto match = view.match(pose, progress_arc_, hi);
    if (match.error < .04) {
      travel_budget_ = std::max(0., travel_budget_ - (match.arc - progress_arc_));
      progress_arc_ = std::max(progress_arc_, match.arc);
    }
  }
  std::vector<Pose> local(
    const Pose & pose, double length = 3.0, Velocity velocity = {}, bool * reaches_goal = nullptr)
  {
    if (previous_pose_) {
      const double travel = distance(pose, *previous_pose_);
      travel_budget_ += 1.5 * travel;
      if (!detached_) {travel_budget_ = std::min(travel_budget_, std::max(.35, 1.5 * travel));}
    }
    previous_pose_ = pose;
    const auto & points = points_;
    PathView view(points);
    // A missed sampled tangent must not freeze progress on a smooth curve.
    // The forward search is paid for by measured displacement and cannot pass
    // an unreached mandatory corner; nearby future loops remain outside it.
    double corner = view.next_corner(progress_arc_);
    if (
      !detached_ && corner <= progress_arc_ + travel_budget_ + .015 &&
      corner < view.length() - 1e-5 && distance(pose, view.at(corner)) < .015 &&
      std::hypot(velocity.vx, velocity.vy) < .04)
    {
      travel_budget_ = std::max(0., travel_budget_ - (corner - progress_arc_));
      progress_arc_ = corner;
    }
    double hi = std::min(view.length(), progress_arc_ + travel_budget_);
    corner = view.next_corner(progress_arc_);
    if (corner < view.length() - 1e-5 && distance(pose, view.at(corner)) > .015) {
      hi = std::min(hi, std::max(progress_arc_, corner - 1e-4));
    }
    const double capture_distance = detached_ ? .06 : .10;
    const auto projected = view.match(pose, progress_arc_, hi, detached_ ? capture_distance : 0.);
    detached_ = projected.error > capture_distance;
    if (!detached_) {
      travel_budget_ = std::max(0., travel_budget_ - (projected.arc - progress_arc_));
      travel_budget_ = std::min(travel_budget_, .35);
      progress_arc_ = std::max(progress_arc_, projected.arc);
    }
    double end = std::min(view.length(), progress_arc_ + length);
    if (reaches_goal) {*reaches_goal = end == view.length();}
    std::vector<Pose> out{view.at(progress_arc_)};
    for (std::size_t i = 1; i < points.size(); ++i) {
      double arc = view.vertex_arc(i);
      if (arc > progress_arc_ + 1e-8 && arc < end - 1e-8) {out.push_back(points[i]);}
    }
    if (end > progress_arc_ + 1e-8) {out.push_back(view.at(end));}
    return out;
  }

private:
  std::vector<Pose> points_;
  bool detached_ = false;
  double progress_arc_ = 0, travel_budget_ = .03;
  std::optional<Pose> previous_pose_;
};
}  // namespace swerve_mppi
