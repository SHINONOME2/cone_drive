// Copyright 2026 ritb04

#ifndef CONE_DRIVE__CONE_DRIVE_HPP_
#define CONE_DRIVE__CONE_DRIVE_HPP_

#include <optional>
#include <vector>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace cone_drive
{

struct Point2D
{
  double x;
  double y;
};

class ConeDrive : public rclcpp::Node
{
public:
  ConeDrive();

private:
  void on_scan(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg);
  void on_timer();
  bool is_scan_timed_out() const;

  std::vector<Point2D> extract_front_points(
    const sensor_msgs::msg::LaserScan & scan) const;
  std::optional<Point2D> find_widest_gap_center(
    const std::vector<Point2D> & front_points) const;
  void publish_velocity(double linear_x, double angular_z);

  double look_distance_{0.50};
  double min_gap_{0.10};
  double speed_{0.05};
  double kp_{1.0};
  double scan_timeout_{0.50};

  bool has_scan_{false};
  rclcpp::Time last_scan_time_{0, 0, RCL_ROS_TIME};
  std::optional<Point2D> latest_target_;
  std::size_t latest_point_count_{0};

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
};

}  // namespace cone_drive

#endif  // CONE_DRIVE__CONE_DRIVE_HPP_
