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

namespace
{
constexpr double kControlPeriodSec = 0.05;
constexpr double kFinishFovRad = 78.0 * M_PI / 180.0;
}  // namespace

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
  declare_driving_parameters();
  declare_planner_parameters();
}

void ConeDrive::declare_driving_parameters()
{
  look_distance_ = this->declare_parameter("look_distance", 0.68);
  half_fov_rad_ = this->declare_parameter("half_fov_deg", 120.0) * M_PI / 180.0;
  lidar_x_offset_ = this->declare_parameter("lidar_x_offset", -0.032);
  speed_max_ = this->declare_parameter("speed_max", 0.21);
  speed_min_ = this->declare_parameter("speed_min", 0.09);
  entry_speed_ = this->declare_parameter("entry_speed", 0.16);
  curvature_slowdown_ = this->declare_parameter("curvature_slowdown", 4.0);
  max_angular_speed_ = this->declare_parameter("max_angular_speed", 2.6);
  scan_timeout_ = this->declare_parameter("scan_timeout", 0.80);
  finish_look_dist_ = this->declare_parameter("finish_look_dist", 0.58);
  min_track_distance_ = this->declare_parameter("min_track_distance", 1.20);
  exit_clear_distance_ = this->declare_parameter("exit_clear_distance", 0.28);
  exit_confirm_scans_ = this->declare_parameter("exit_confirm_scans", 2);
}

void ConeDrive::declare_planner_parameters()
{
  PlannerConfig cfg;
  cfg.arc_length = this->declare_parameter("arc_length", 0.36);
  cfg.max_curvature = this->declare_parameter("max_curvature", 3.2);
  cfg.smoothness_weight = this->declare_parameter("smoothness_weight", 0.005);
  cfg.min_clearance_cap = this->declare_parameter("min_clearance_cap", 0.25);
  cfg.safety_radius = this->declare_parameter("safety_radius", 0.12);
  planner_ = ArcPlanner(cfg);
}

void ConeDrive::on_scan(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
{
  latest_summary_ = extract_scan_summary(*msg);
  update_track_state(latest_summary_);
  latest_arc_ = planner_.select_best_arc(
    latest_summary_.obstacle_points, prev_curvature_);
  prev_curvature_ = latest_arc_.curvature;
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
  if (state_ == TrackState::FINISHED || is_scan_timed_out()) {
    publish_velocity(0.0, 0.0);
    if (state_ == TrackState::FINISHED && !finish_logged_) {
      finish_logged_ = true;
      RCLCPP_INFO(this->get_logger(), "Track finished; robot stopped safely.");
    }
    return;
  }
  const auto [linear_x, angular_z] = compute_active_command();
  publish_velocity(linear_x, angular_z);
  advance_distance_state(linear_x, kControlPeriodSec);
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
    const Point2D pt{r * std::cos(raw_theta) + lidar_x_offset_, r * std::sin(raw_theta)};
    const double rb = std::hypot(pt.x, pt.y);
    const double thb = std::atan2(pt.y, pt.x);
    if (std::abs(thb) <= half_fov_rad_) {
      summary.obstacle_points.push_back(pt);
      summary.min_body_clearance = std::min(summary.min_body_clearance, rb);
      if (rb <= finish_look_dist_ && std::abs(thb) <= kFinishFovRad) {
        ++summary.near_front_count;
      }
      update_entry_markers(pt, summary);
    }
  }
  return summary;
}

void ConeDrive::update_entry_markers(const Point2D & pt, ScanSummary & summary) const
{
  if (pt.x >= 0.0 && pt.x <= 0.35 && pt.y >= 0.05 && pt.y <= 0.35) {
    summary.flank_left = true;
  }
  if (pt.x >= 0.0 && pt.x <= 0.35 && pt.y <= -0.05 && pt.y >= -0.35) {
    summary.flank_right = true;
  }
  if (pt.x > 0.05 && pt.y >= 0.04 && pt.y <= 0.35) {
    if (!summary.entry_left || pt.x < summary.entry_left->x) {
      summary.entry_left = pt;
    }
  }
  if (pt.x > 0.05 && pt.y <= -0.04 && pt.y >= -0.35) {
    if (!summary.entry_right || pt.x < summary.entry_right->x) {
      summary.entry_right = pt;
    }
  }
}

void ConeDrive::set_state(TrackState next, const char * name)
{
  state_ = next;
  RCLCPP_INFO(this->get_logger(), "State -> %s", name);
}

void ConeDrive::update_track_state(const ScanSummary & summary)
{
  if (state_ == TrackState::WAIT_TRACK) {
    if (summary.flank_left && summary.flank_right) {
      set_state(TrackState::IN_TRACK, "IN_TRACK");
    }
    return;
  }
  if (state_ == TrackState::IN_TRACK) {
    no_cone_scans_ = (summary.near_front_count == 0) ? (no_cone_scans_ + 1) : 0;
    if (in_track_distance_ >= min_track_distance_ && no_cone_scans_ >= exit_confirm_scans_) {
      set_state(TrackState::EXITING, "EXITING");
      exit_distance_ = 0.0;
    }
    return;
  }
  if (state_ == TrackState::EXITING && summary.near_front_count >= 2) {
    set_state(TrackState::IN_TRACK, "IN_TRACK (cones reappeared)");
    no_cone_scans_ = 0;
  }
}

std::pair<double, double> ConeDrive::compute_active_command() const
{
  if (state_ == TrackState::WAIT_TRACK) {
    return compute_entry_command();
  }
  if (state_ == TrackState::EXITING) {
    return {std::min(speed_max_, 0.18), 0.0};
  }
  return compute_velocity_command(latest_arc_, latest_summary_.min_body_clearance);
}

std::pair<double, double> ConeDrive::compute_entry_command() const
{
  if (latest_summary_.entry_left && latest_summary_.entry_right) {
    const double mx = 0.5 * (latest_summary_.entry_left->x + latest_summary_.entry_right->x);
    const double my = 0.5 * (latest_summary_.entry_left->y + latest_summary_.entry_right->y);
    const double heading = std::atan2(my, std::max(mx, 0.1));
    return {entry_speed_, std::clamp(1.5 * heading, -1.5, 1.5)};
  }
  return {entry_speed_, 0.0};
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

void ConeDrive::advance_distance_state(double linear_x, double dt)
{
  if (state_ == TrackState::IN_TRACK) {
    in_track_distance_ += linear_x * dt;
  } else if (state_ == TrackState::EXITING) {
    exit_distance_ += linear_x * dt;
    if (exit_distance_ >= exit_clear_distance_) {
      set_state(TrackState::FINISHED, "FINISHED");
    }
  }
}

void ConeDrive::publish_velocity(double linear_x, double angular_z)
{
  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.stamp = this->now();
  cmd.twist.linear.x = linear_x;
  cmd.twist.angular.z = angular_z;
  cmd_pub_->publish(cmd);
}

void ConeDrive::stop_robot()
{
  publish_velocity(0.0, 0.0);
}

}  // namespace cone_drive