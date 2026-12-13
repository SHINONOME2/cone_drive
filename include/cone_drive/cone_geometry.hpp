// Copyright 2026 ritb04

#ifndef CONE_DRIVE__CONE_GEOMETRY_HPP_
#define CONE_DRIVE__CONE_GEOMETRY_HPP_

#include <cmath>
#include <cstddef>
#include <vector>

#include "cone_drive/arc_planner.hpp"

namespace cone_drive
{

inline double distance_between(const Point2D & a, const Point2D & b)
{
  return std::hypot(b.x - a.x, b.y - a.y);
}

inline std::vector<Point2D> cluster_centers(const std::vector<Point2D> & points)
{
  constexpr double kLinkDist = 0.05;
  std::vector<Point2D> centers;
  double sum_x = 0.0;
  double sum_y = 0.0;
  int count = 0;
  for (std::size_t i = 0; i < points.size(); ++i) {
    const bool is_new_cluster = i > 0 && distance_between(points[i - 1], points[i]) > kLinkDist;
    if (is_new_cluster) {
      centers.push_back(Point2D{sum_x / count, sum_y / count});
      sum_x = 0.0;
      sum_y = 0.0;
      count = 0;
    }
    sum_x += points[i].x;
    sum_y += points[i].y;
    ++count;
  }
  if (count > 0) {
    centers.push_back(Point2D{sum_x / count, sum_y / count});
  }
  return centers;
}

inline void add_bridge_points(
  const Point2D & a, const Point2D & b, double step, std::vector<Point2D> & out)
{
  const int pieces = static_cast<int>(distance_between(a, b) / step);
  for (int k = 1; k < pieces; ++k) {
    const double t = static_cast<double>(k) / pieces;
    out.push_back(Point2D{a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)});
  }
}

inline std::vector<Point2D> bridge_cone_gaps(
  const std::vector<Point2D> & points, double max_gap, double step)
{
  const auto centers = cluster_centers(points);
  std::vector<Point2D> result = points;
  for (std::size_t i = 0; i < centers.size(); ++i) {
    for (std::size_t j = i + 1; j < centers.size(); ++j) {
      if (distance_between(centers[i], centers[j]) <= max_gap) {
        add_bridge_points(centers[i], centers[j], step, result);
      }
    }
  }
  return result;
}

}  // namespace cone_drive

#endif  // CONE_DRIVE__CONE_GEOMETRY_HPP_