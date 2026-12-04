// Copyright 2026 zz990099
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include "swerve_mppi/critic.hpp"
namespace swerve_mppi_ros
{
// The inflation layer encodes inscribed clearance at the robot center.
class CostmapCritic final : public swerve_mppi::Critic
{
public:
  swerve_mppi::Rejection rejection_reason() const override
  {
    return swerve_mppi::Rejection::Collision;
  }
  explicit CostmapCritic(double weight = 5, bool unknown_is_obstacle = true, double radius = 0)
  : weight_(weight), radius_(radius), unknown_(unknown_is_obstacle)
  {
    if (!std::isfinite(weight) || weight < 0 || !std::isfinite(radius) || radius < 0) {
      throw std::invalid_argument("invalid costmap critic configuration");
    }
  }
  using Point = std::array<double, 2>;
  void set_footprint(std::vector<Point> points)
  {
    if (points.size() < 3) {throw std::invalid_argument("invalid footprint polygon");}
    double radius = 0;
    for (const auto & point : points) {
      if (!std::isfinite(point[0]) || !std::isfinite(point[1])) {
        throw std::invalid_argument("nonfinite footprint vertex");
      }
      radius = std::max(radius, std::hypot(point[0], point[1]));
    }
    if (radius <= 0) {throw std::invalid_argument("empty footprint");}
    polygon_ = std::move(points);
    radius_ = radius;
  }
  void score(
    const swerve_mppi::CriticContext & c, const std::vector<swerve_mppi::Trajectory> & batch,
    std::vector<double> & costs) const override
  {
    const auto & map = c.input.map;
    if (!map.valid()) {throw std::invalid_argument("costmap missing");}
    // Empty maps need only the swept footprint bounds. A rectangle is convex,
    // so segment endpoints suffice; occupied/unknown maps retain full sweep tests.
    const bool all_free = std::all_of(
      map.data, map.data + map.width * map.height, [](std::uint8_t v) {return v == 0;});
    if (all_free) {
      bool inside = true;
      for (const auto & trajectory : batch) {
        for (const auto & state : trajectory.states) {
          std::size_t x, y;
          inside &= map.world_to_map(state.pose.x - radius_, state.pose.y - radius_, x, y) &&
            map.world_to_map(state.pose.x + radius_, state.pose.y + radius_, x, y);
        }
      }
      if (inside) {return;}
    }
    auto evaluate = [&](const swerve_mppi::Pose & pose) {
        const double inf = std::numeric_limits<double>::infinity();
        std::size_t x0, y0, x1, y1, mx, my;
        if (!map.world_to_map(pose.x, pose.y, mx, my)) {return inf;}
        const auto center = map.data[my * map.width + mx];
        if (center == 253 || center == 254 || (center == 255 && unknown_)) {return inf;}
        const bool disk_inside = map.world_to_map(pose.x - radius_, pose.y - radius_, x0, y0) &&
          map.world_to_map(pose.x + radius_, pose.y + radius_, x1, y1);
        if (all_free && disk_inside) {return 0.;}
        std::vector<Point> vertices;
        if (!polygon_.empty()) {
          vertices.reserve(polygon_.size());
          const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
          x0 = map.width;
          y0 = map.height;
          x1 = y1 = 0;
          for (const auto & p : polygon_) {
            Point v{pose.x + c * p[0] - s * p[1], pose.y + s * p[0] + c * p[1]};
            if (!map.world_to_map(v[0], v[1], mx, my)) {return inf;}
            x0 = std::min(x0, mx);
            x1 = std::max(x1, mx);
            y0 = std::min(y0, my);
            y1 = std::max(y1, my);
            vertices.push_back(v);
          }
        } else if (!disk_inside) {
          return inf;
        }
        for (std::size_t iy = y0; iy <= y1; ++iy) {
          for (std::size_t ix = x0; ix <= x1; ++ix) {
            const auto value = map.data[iy * map.width + ix];
            if (value != 254 && !(unknown_ && value == 255)) {continue;}
            const double left = map.origin_x + ix * map.resolution;
            const double bottom = map.origin_y + iy * map.resolution;
            if (!vertices.empty()) {
              if (covers_cell(vertices, left, bottom, map.resolution)) {return inf;}
            } else {
              const double dx = pose.x - std::clamp(pose.x, left, left + map.resolution);
              const double dy = pose.y - std::clamp(pose.y, bottom, bottom + map.resolution);
              if (std::hypot(dx, dy) <= radius_) {return inf;}
            }
          }
        }
        return center == 255 ? 0. : center / 254.;
      };
    for (std::size_t k = 0; k < batch.size(); ++k) {
      const auto & states = batch[k].states;
      if (!batch[k].valid) {continue;}
      for (std::size_t i = 0; i < states.size(); ++i) {
        const auto & a = states[i ? i - 1 : i].pose;
        const auto & b = states[i].pose;
        const double yaw = swerve_mppi::wrap_angle(b.yaw - a.yaw);
        const double length = swerve_mppi::distance(a, b) + radius_ * std::abs(yaw);
        if (!std::isfinite(length) || length / map.resolution > 10000) {
          costs[k] = std::numeric_limits<double>::infinity();
          break;
        }
        const int steps = std::max(1, static_cast<int>(std::ceil(length / (map.resolution * 0.5))));
        double worst = 0;
        for (int s = 0; s <= steps; ++s) {
          const double f = static_cast<double>(s) / steps;
          worst = std::max(
            worst, evaluate({a.x + (b.x - a.x) * f, a.y + (b.y - a.y) * f, a.yaw + yaw * f}));
        }
        if (!std::isfinite(worst)) {
          costs[k] = std::numeric_limits<double>::infinity();
        } else {
          costs[k] += weight_ * c.config.model_dt * worst;
        }
        if (!std::isfinite(costs[k])) {break;}
      }
    }
  }

private:
  // A cell intersects a simple polygon if an edge crosses its box or its center is inside.
  static bool covers_cell(const std::vector<Point> & vertices, double x, double y, double size)
  {
    const Point lower{x, y}, center{x + size / 2, y + size / 2};
    bool inside = false;
    Point a = vertices.back();
    for (const Point & b : vertices) {
      double enter = 0, leave = 1;
      for (std::size_t axis = 0; axis < 2; ++axis) {
        const double d = b[axis] - a[axis];
        if (d == 0) {
          if (a[axis] < lower[axis] || a[axis] > lower[axis] + size) {leave = -1;}
        } else {
          const double first = (lower[axis] - a[axis]) / d;
          const double last = (lower[axis] + size - a[axis]) / d;
          enter = std::max(enter, std::min(first, last));
          leave = std::min(leave, std::max(first, last));
        }
      }
      if (enter <= leave) {return true;}
      if (
        (a[1] > center[1]) != (b[1] > center[1]) &&
        center[0] < a[0] + (center[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]))
      {
        inside = !inside;
      }
      a = b;
    }
    return inside;
  }
  std::vector<Point> polygon_;
  double weight_, radius_;
  bool unknown_;
};
}  // namespace swerve_mppi_ros
