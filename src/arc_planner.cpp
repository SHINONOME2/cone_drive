// Copyright 2026 ritb04

#include "cone_drive/arc_planner.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>
#include <vector>

namespace cone_drive
{

ArcPlanner::ArcPlanner(const PlannerConfig & config)
: config_(config)
{
  build_candidate_arcs();
}

void ArcPlanner::build_candidate_arcs()
{
  const int steps = std::max(3, config_.curvature_steps);
  curvatures_.reserve(static_cast<std::size_t>(steps));
  candidate_arcs_.reserve(static_cast<std::size_t>(steps));
  for (int i = 0; i < steps; ++i) {
    const double ratio = static_cast<double>(i) / static_cast<double>(steps - 1);
    const double curvature = -config_.max_curvature + 2.0 * config_.max_curvature * ratio;
    curvatures_.push_back(curvature);
    candidate_arcs_.push_back(sample_arc(curvature));
  }
}

std::vector<Point2D> ArcPlanner::sample_arc(double curvature) const
{
  static constexpr std::array<double, 7> kFractions{0.12, 0.25, 0.40, 0.55, 0.72, 0.88, 1.0};
  std::vector<Point2D> arc;
  arc.reserve(kFractions.size());
  for (const double frac : kFractions) {
    const double s = config_.arc_length * frac;
    if (std::abs(curvature) < 1e-4) {
      arc.push_back(Point2D{s, 0.0});
    } else {
      const double phi = curvature * s;
      arc.push_back(Point2D{std::sin(phi) / curvature, (1.0 - std::cos(phi)) / curvature});
    }
  }
  return arc;
}

double ArcPlanner::min_distance_to_points(
  const Point2D & query,
  const std::vector<Point2D> & points) const
{
  double best_dist = 9.9;
  for (const auto & pt : points) {
    const double dist = std::hypot(query.x - pt.x, query.y - pt.y);
    best_dist = std::min(best_dist, dist);
  }
  return best_dist;
}

std::pair<double, double> ArcPlanner::evaluate_arc(
  const std::vector<Point2D> & arc,
  const std::vector<Point2D> & points) const
{
  double bottleneck = 9.9;
  double mean_sum = 0.0;
  for (const auto & sample : arc) {
    const double step_min = min_distance_to_points(sample, points);
    bottleneck = std::min(bottleneck, step_min);
    mean_sum += std::min(step_min, config_.mean_clearance_cap);
  }
  const double mean_clear = mean_sum / static_cast<double>(arc.size());
  return {bottleneck, mean_clear};
}

double ArcPlanner::score_arc(
  double bottleneck, double mean_clear,
  double curvature, double prev_curvature) const
{
  const double violation = std::max(0.0, config_.safety_radius - bottleneck);
  return std::min(bottleneck, config_.min_clearance_cap) + 0.35 * mean_clear -
         0.002 * std::abs(curvature) -
         config_.smoothness_weight * std::abs(curvature - prev_curvature) -
         config_.safety_weight * violation;
}

ArcCommand ArcPlanner::select_best_arc(
  const std::vector<Point2D> & points,
  double prev_curvature) const
{
  if (points.empty()) {
    return ArcCommand{0.0, 0.30};
  }
  double best_score = -1e9;
  ArcCommand best{0.0, 0.30};
  for (std::size_t i = 0; i < curvatures_.size(); ++i) {
    const auto [bottleneck, mean_clear] = evaluate_arc(candidate_arcs_[i], points);
    const double kap = curvatures_[i];
    const double score = score_arc(bottleneck, mean_clear, kap, prev_curvature);
    if (score > best_score) {
      best_score = score;
      best = ArcCommand{kap, bottleneck};
    }
  }
  return best;
}

}  // namespace cone_drive