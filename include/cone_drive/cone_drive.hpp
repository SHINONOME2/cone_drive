// Copyright 2026 ritb04

#ifndef CONE_DRIVE__CONE_DRIVE_HPP_
#define CONE_DRIVE__CONE_DRIVE_HPP_

#include <optional>
#include <utility>
#include <vector>

#include "cone_drive/arc_planner.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace cone_drive
{

struct ScanSummary
{
  std::vector<Point2D> obstacle_points;
  double min_body_clearance{9.9};
};

class ConeDrive : public rclcpp::Node
{
public:
  ConeDrive();

private:
  void declare_parameters();
  void on_scan(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg);
  void on_timer();
  bool is_scan_timed_out() const;

  ScanSummary extract_scan_summary(
    const sensor_msgs::msg::LaserScan & scan) const;
  std::pair<double, double> compute_velocity_command(
    const ArcCommand & arc,
    double min_body_clearance) const;
  void publish_velocity(double linear_x, double angular_z);

  double look_distance_{0.68};
  double fov_rad_{2.0944};
  double lidar_x_offset_{-0.032};
  double speed_max_{0.21};
  double speed_min_{0.09};
  double curvature_slowdown_{4.0};
  double max_angular_speed_{2.6};
  double scan_timeout_{0.50};

  ArcPlanner planner_;
  bool has_scan_{false};
  rclcpp::Time last_scan_time_{0, 0, RCL_ROS_TIME};
  double prev_curvature_{0.0};
  ArcCommand latest_arc_;
  double latest_body_clearance_{9.9};

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
};

}  // namespace cone_drive

#endif  // CONE_DRIVE__CONE_DRIVE_HPP_
