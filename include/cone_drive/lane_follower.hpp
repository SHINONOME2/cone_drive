// Copyright 2026 ritb04

#ifndef CONE_DRIVE__LANE_FOLLOWER_HPP_
#define CONE_DRIVE__LANE_FOLLOWER_HPP_

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

#include "cone_drive/arc_planner.hpp"
#include "cone_drive/cone_geometry.hpp"

namespace cone_drive
{

struct LaneConfig
{
  double lane_half_width{0.20};
  double min_x{0.05};
  double max_x{0.55};
  double max_side_y{0.50};
  double min_lookahead{0.01};
  double repulsion_radius{0.19};
  double repulsion_gain{6.0};
  double heading_hold_gain{2.0};
};

struct LaneTarget
{
  std::optional<Point2D> aim;
  int sides{0};
};

inline std::optional<Point2D> side_anchor(std::vector<Point2D> side)
{
  if (side.empty()) {
    return std::nullopt;
  }
  std::sort(
    side.begin(), side.end(), [](const Point2D & a, const Point2D & b) {
      return a.x * a.x + a.y * a.y < b.x * b.x + b.y * b.y;
    });
  if (side.size() > 1 && distance_between(side[0], side[1]) <= 0.30) {
    return Point2D{0.5 * (side[0].x + side[1].x), 0.5 * (side[0].y + side[1].y)};
  }
  return side[0];
}

inline LaneTarget find_lane_target(const std::vector<Point2D> & cones, const LaneConfig & cfg)
{
  std::vector<Point2D> left;
  std::vector<Point2D> right;
  for (const auto & cone : cones) {
    const bool in_range = cone.x >= cfg.min_x && cone.x <= cfg.max_x &&
      std::abs(cone.y) <= cfg.max_side_y;
    if (in_range) {
      (cone.y >= 0.0 ? left : right).push_back(cone);
    }
  }
  const auto l = side_anchor(left);
  const auto r = side_anchor(right);
  LaneTarget target;
  if (l && r) {
    target.aim = Point2D{0.5 * (l->x + r->x), 0.5 * (l->y + r->y)};
    target.sides = 2;
  } else if (l) {
    target.aim = Point2D{l->x, l->y - cfg.lane_half_width};
    target.sides = 1;
  } else if (r) {
    target.aim = Point2D{r->x, r->y + cfg.lane_half_width};
    target.sides = 1;
  }
  return target;
}

inline double lane_curvature(const Point2D & aim, double min_lookahead)
{
  const double dist_sq = std::max(aim.x * aim.x + aim.y * aim.y, min_lookahead * min_lookahead);
  return 2.0 * aim.y / dist_sq;
}

inline double heading_hold_curvature(double yaw_error, double gain)
{
  return -gain * std::clamp(yaw_error, -1.0, 1.0);
}

inline double repulsion_curvature(const std::vector<Point2D> & cones, const LaneConfig & cfg)
{
  double sum = 0.0;
  for (const auto & cone : cones) {
    const double dist = std::hypot(cone.x, cone.y);
    if (cone.x < -0.02 || dist >= cfg.repulsion_radius) {
      continue;
    }
    sum += (cone.y >= 0.0 ? -1.0 : 1.0) * (cfg.repulsion_radius - dist);
  }
  return cfg.repulsion_gain * sum;
}

}  // namespace cone_drive

#endif  // CONE_DRIVE__LANE_FOLLOWER_HPP_