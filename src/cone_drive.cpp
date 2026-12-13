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
  declare_lane_parameters();
  declare_script_parameters();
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
  gap_bridge_max_ = this->declare_parameter("gap_bridge_max", 0.26);
  gap_bridge_step_ = this->declare_parameter("gap_bridge_step", 0.04);
}

void ConeDrive::declare_lane_parameters()
{
  use_lane_follow_ = this->declare_parameter("use_lane_follow", false);
  lane_smoothing_ = this->declare_parameter("lane_smoothing", 0.6);
  lane_config_.lane_half_width = this->declare_parameter("lane_half_width", 0.20);
  lane_config_.min_lookahead = this->declare_parameter("lane_min_lookahead", 0.30);
  lane_config_.repulsion_gain = this->declare_parameter("repulsion_gain", 6.0);
  lane_config_.heading_hold_gain = this->declare_parameter("heading_hold_gain", 2.0);
}

void ConeDrive::declare_script_parameters()
{
  script_enabled_ = this->declare_parameter("script_enabled", true);
  cone_spacing_ = this->declare_parameter("cone_spacing", 0.20);
  turn1_cones_ = this->declare_parameter("turn1_cones", 7.5);
  turn2_cones_ = this->declare_parameter("turn2_cones", 6.0);
  turn1_deg_ = this->declare_parameter("turn1_deg", -70.0);
  turn2_deg_ = this->declare_parameter("turn2_deg", 00.0);
  turn_speed_ = this->declare_parameter("turn_speed", 0.8);
  turn_scale_ = this->declare_parameter("turn_scale", 1.0);
}

void ConeDrive::declare_planner_parameters()
{
  PlannerConfig cfg;
  cfg.arc_length = this->declare_parameter("arc_length", 0.36);
  cfg.max_curvature = this->declare_parameter("max_curvature", 3.2);
  cfg.smoothness_weight = this->declare_parameter("smoothness_weight", 0.005);
  cfg.min_clearance_cap = this->declare_parameter("min_clearance_cap", 0.25);
  cfg.safety_radius = this->declare_parameter("safety_radius", 0.12);
  max_curvature_ = cfg.max_curvature;
  planner_ = ArcPlanner(cfg);
}

void ConeDrive::on_scan(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
{
  latest_summary_ = extract_scan_summary(*msg);
  update_track_state(latest_summary_);
  latest_arc_ = plan_arc(latest_summary_.obstacle_points);
  prev_curvature_ = latest_arc_.curvature;
  last_scan_time_ = this->now();
  has_scan_ = true;
}

ArcCommand ConeDrive::plan_arc(const std::vector<Point2D> & points)
{
  if (use_lane_follow_) {
    return follow_lane(cluster_centers(points));
  }
  return planner_.select_best_arc(
    bridge_cone_gaps(points, gap_bridge_max_, gap_bridge_step_), prev_curvature_);
}

ArcCommand ConeDrive::follow_lane(const std::vector<Point2D> & cones)
{
  const LaneTarget target = find_lane_target(cones, lane_config_);
  double raw = heading_hold_curvature(yaw_est_, lane_config_.heading_hold_gain);
  if (target.aim) {
    raw = lane_curvature(*target.aim, lane_config_.min_lookahead);
    yaw_est_ = 0.0;
  }
  raw += repulsion_curvature(cones, lane_config_);
  const double blended = lane_smoothing_ * raw + (1.0 - lane_smoothing_) * prev_curvature_;
  const double kappa = std::clamp(blended, -max_curvature_, max_curvature_);
  RCLCPP_INFO_THROTTLE(
    this->get_logger(), *this->get_clock(), 500,
    "lane sides=%d kappa=%.2f yaw=%.2f", target.sides, kappa, yaw_est_);
  return ArcCommand{kappa, 0.30};
}

bool ConeDrive::is_scan_timed_out() const
{
  if (!has_scan_) {
    return true;
  }
  return (this->now() - last_scan_time_).seconds() > scan_timeout_;
}

bool ConeDrive::is_turning() const
{
  const bool in_turn_phase = script_phase_ == 1 || script_phase_ == 3;
  return script_enabled_ && state_ == TrackState::IN_TRACK && in_turn_phase;
}

double ConeDrive::turn_target_rad() const
{
  const double deg = (script_phase_ == 1) ? turn1_deg_ : turn2_deg_;
  return deg * M_PI / 180.0 * turn_scale_;
}

void ConeDrive::begin_phase(int phase)
{
  script_phase_ = phase;
  phase_distance_ = 0.0;
  turn_progress_ = 0.0;
  prev_curvature_ = 0.0;
  RCLCPP_INFO(this->get_logger(), "Script phase -> %d", phase);
}

void ConeDrive::update_script_phase()
{
  if (!script_enabled_ || state_ != TrackState::IN_TRACK) {
    return;
  }
  const bool turn_done = is_turning() && std::abs(turn_progress_) >= std::abs(turn_target_rad());
  if (script_phase_ == 0 && phase_distance_ >= turn1_cones_ * cone_spacing_) {
    begin_phase(1);
  } else if (script_phase_ == 2 && phase_distance_ >= turn2_cones_ * cone_spacing_) {
    begin_phase(3);
  } else if (turn_done) {
    begin_phase(script_phase_ + 1);
  }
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
  update_script_phase();
  const auto [linear_x, angular_z] = compute_active_command();
  publish_velocity(linear_x, angular_z);
  yaw_est_ += angular_z * kControlPeriodSec;
  if (is_turning()) {
    turn_progress_ += angular_z * kControlPeriodSec;
  }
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
      yaw_est_ = 0.0;
      set_state(TrackState::IN_TRACK, "IN_TRACK");
    }
    return;
  }
  if (state_ == TrackState::IN_TRACK) {
    if (is_turning()) {
      no_cone_scans_ = 0;
      return;
    }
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
  if (is_turning()) {
    return {0.0, std::copysign(turn_speed_, turn_target_rad())};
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
  const double hold = heading_hold_curvature(yaw_est_, lane_config_.heading_hold_gain);
  return {entry_speed_, hold * entry_speed_};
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
    phase_distance_ += linear_x * dt;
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