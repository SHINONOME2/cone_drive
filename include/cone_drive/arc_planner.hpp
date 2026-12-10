// Copyright 2026 ritb04

#ifndef CONE_DRIVE__ARC_PLANNER_HPP_
#define CONE_DRIVE__ARC_PLANNER_HPP_

#include <utility>
#include <vector>

namespace cone_drive
{

struct Point2D
{
  double x;
  double y;
};

struct PlannerConfig
{
  double arc_length{0.36};
  double max_curvature{3.2};
  int curvature_steps{33};
  double smoothness_weight{0.005};
  double min_clearance_cap{0.20};
  double mean_clearance_cap{0.22};
};

struct ArcCommand
{
  double curvature{0.0};
  double min_clearance{0.30};
};

class ArcPlanner
{
public:
  explicit ArcPlanner(const PlannerConfig & config = PlannerConfig{});

  ArcCommand select_best_arc(
    const std::vector<Point2D> & points,
    double prev_curvature) const;

private:
  void build_candidate_arcs();
  std::vector<Point2D> sample_arc(double curvature) const;
  std::pair<double, double> evaluate_arc(
    const std::vector<Point2D> & arc,
    const std::vector<Point2D> & points) const;
  double min_distance_to_points(
    const Point2D & query,
    const std::vector<Point2D> & points) const;

  PlannerConfig config_;
  std::vector<double> curvatures_;
  std::vector<std::vector<Point2D>> candidate_arcs_;
};

}  // namespace cone_drive

#endif  // CONE_DRIVE__ARC_PLANNER_HPP_
