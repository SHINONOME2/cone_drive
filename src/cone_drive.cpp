// Copyright 2026 ritb04

#include "cone_drive/cone_drive.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>
#include <vector>

using namespace std::chrono_literals;

namespace cone_drive
{

ConeDrive::ConeDrive()
: Node("cone_drive")
{
  declare_parameters();
  last_scan_time_ = this->now();
  scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan", rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {on_scan(msg);});
  cmd_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
  control_timer_ = this->create_wall_timer(50ms, [this]() {on_timer();});
}

void ConeDrive::declare_parameters()
{
  look_distance_ = this->declare_parameter("look_distance", 0.68);
  const double fov_deg = this->declare_parameter("fov_deg", 120.0);
  fov_rad_ = fov_deg * M_PI / 180.0;
  lidar_x_offset_ = this->declare_parameter("lidar_x_offset", -0.032);
  speed_max_ = this->declare_parameter("speed_max", 0.21);
  speed_min_ = this->declare_parameter("speed_min", 0.09);
  curvature_slowdown_ = this->declare_parameter("curvature_slowdown", 4.0);
  max_angular_speed_ = this->declare_parameter("max_angular_speed", 2.6);
  scan_timeout_ = this->declare_parameter("scan_timeout", 0.50);

  PlannerConfig cfg;
  cfg.arc_length = this->declare_parameter("arc_length", 0.36);
  cfg.max_curvature = this->declare_parameter("max_curvature", 3.2);
  cfg.smoothness_weight = this->declare_parameter("smoothness_weight", 0.005);
  planner_ = ArcPlanner(cfg);
}

void ConeDrive::on_scan(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
{
  const ScanSummary summary = extract_scan_summary(*msg);
  latest_arc_ = planner_.select_best_arc(summary.obstacle_points, prev_curvature_);
  prev_curvature_ = latest_arc_.curvature;
  latest_body_clearance_ = summary.min_body_clearance;
  last_scan_time_ = this->now();
  has_scan_ = true;
}

bool ConeDrive::is_scan_timed_out() const
{
  if (!has_scan_) {
    return true;
  }
  return (this->now() - last_scan_time_).seconds() > scan_timeout_;
}

void ConeDrive::on_timer()
{
  if (is_scan_timed_out()) {
    publish_velocity(0.0, 0.0);
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "Scan timeout detected; stopping robot.");
    return;
  }
  const auto [linear_x, angular_z] =
    compute_velocity_command(latest_arc_, latest_body_clearance_);
  publish_velocity(linear_x, angular_z);
}

ScanSummary ConeDrive::extract_scan_summary(
  const sensor_msgs::msg::LaserScan & scan) const
{
  ScanSummary summary;
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double r = scan.ranges[i];
    if (!std::isfinite(r) || r < 0.12 || r > look_distance_) {
      continue;
    }
    const double raw_theta = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    const double x = r * std::cos(raw_theta) + lidar_x_offset_;
    const double y = r * std::sin(raw_theta);
    const double rb = std::hypot(x, y);
    if (std::abs(std::atan2(y, x)) <= fov_rad_) {
      summary.obstacle_points.push_back(Point2D{x, y});
      summary.min_body_clearance = std::min(summary.min_body_clearance, rb);
    }
  }
  return summary;
}

std::pair<double, double> ConeDrive::compute_velocity_command(
  const ArcCommand & arc,
  double min_body_clearance) const
{
  const double curv_factor = std::max(0.0, 1.0 - std::abs(arc.curvature) / curvature_slowdown_);
  const double effective_clear = std::min(arc.min_clearance, min_body_clearance);
  const double clear_factor = std::clamp((effective_clear - 0.11) / 0.06, 0.0, 1.0);
  double linear_x =
    speed_min_ + (speed_max_ - speed_min_) * curv_factor * (0.45 + 0.55 * clear_factor);
  double angular_z = arc.curvature * linear_x;
  if (std::abs(angular_z) > max_angular_speed_) {
    const double scale = max_angular_speed_ / std::abs(angular_z);
    angular_z *= scale;
    linear_x *= scale;
  }
  return {linear_x, angular_z};
}

void ConeDrive::publish_velocity(double linear_x, double angular_z)
{
  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.stamp = this->now();
  cmd.twist.linear.x = linear_x;
  cmd.twist.angular.z = angular_z;
  cmd_pub_->publish(cmd);
}

}  // namespace cone_drive
