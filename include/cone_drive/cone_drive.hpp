// Copyright 2026 ritb04

#ifndef CONE_DRIVE__CONE_DRIVE_HPP_
#define CONE_DRIVE__CONE_DRIVE_HPP_

#include <optional>
#include <utility>
#include <vector>

#include "cone_drive/arc_planner.hpp"
#include "cone_drive/cone_geometry.hpp"
#include "cone_drive/lane_follower.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace cone_drive
{

enum class TrackState
{
  WAIT_TRACK,
  IN_TRACK,
  EXITING,
  FINISHED
};

struct ScanSummary
{
  std::vector<Point2D> obstacle_points;
  double min_body_clearance{9.9};
  int near_front_count{0};
  bool flank_left{false};
  bool flank_right{false};
  std::optional<Point2D> entry_left;
  std::optional<Point2D> entry_right;
};

class ConeDrive : public rclcpp::Node
{
public:
  ConeDrive();
  void stop_robot();

private:
  void declare_parameters();
  void declare_driving_parameters();
  void declare_lane_parameters();
  void declare_script_parameters();
  void declare_planner_parameters();
  void on_scan(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg);
  void on_timer();
  bool is_scan_timed_out() const;

  ScanSummary extract_scan_summary(
    const sensor_msgs::msg::LaserScan & scan) const;
  void update_entry_markers(const Point2D & pt, ScanSummary & summary) const;
  void update_track_state(const ScanSummary & summary);
  void set_state(TrackState next, const char * name);

  void update_script_phase();
  void begin_phase(int phase);
  bool is_turning() const;
  double turn_target_rad() const;

  ArcCommand plan_arc(const std::vector<Point2D> & points);
  ArcCommand follow_lane(const std::vector<Point2D> & cones);
  std::pair<double, double> compute_active_command() const;
  std::pair<double, double> compute_entry_command() const;
  std::pair<double, double> compute_velocity_command(
    const ArcCommand & arc,
    double min_body_clearance) const;
  void advance_distance_state(double linear_x, double dt);
  void publish_velocity(double linear_x, double angular_z);

  double look_distance_{0.68};
  double half_fov_rad_{2.0944};
  double lidar_x_offset_{-0.032};
  double speed_max_{0.21};
  double speed_min_{0.09};
  double entry_speed_{0.16};
  double curvature_slowdown_{4.0};
  double max_angular_speed_{2.6};
  double scan_timeout_{0.80};
  double finish_look_dist_{0.58};
  double min_track_distance_{1.20};
  double exit_clear_distance_{0.28};
  int exit_confirm_scans_{2};
  double gap_bridge_max_{0.26};
  double gap_bridge_step_{0.04};
  bool use_lane_follow_{false};
  double lane_smoothing_{0.6};
  double max_curvature_{3.2};
  LaneConfig lane_config_;

  bool script_enabled_{true};
  double cone_spacing_{0.20};
  double turn1_cones_{3.0};
  double turn2_cones_{4.0};
  double turn1_deg_{-90.0};
  double turn2_deg_{90.0};
  double turn_speed_{0.8};
  double turn_scale_{1.0};
  int script_phase_{0};
  double phase_distance_{0.0};
  double turn_progress_{0.0};

  ArcPlanner planner_;
  TrackState state_{TrackState::WAIT_TRACK};
  bool has_scan_{false};
  rclcpp::Time last_scan_time_{0, 0, RCL_ROS_TIME};
  double prev_curvature_{0.0};
  double yaw_est_{0.0};
  ArcCommand latest_arc_;
  ScanSummary latest_summary_;
  int no_cone_scans_{0};
  double in_track_distance_{0.0};
  double exit_distance_{0.0};
  bool finish_logged_{false};

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
};

}  // namespace cone_drive

#endif  // CONE_DRIVE__CONE_DRIVE_HPP_