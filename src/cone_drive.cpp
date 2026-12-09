// Copyright 2026 ritb04

#include "cone_drive/cone_drive.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <vector>

using namespace std::chrono_literals;

namespace cone_drive
{

ConeDrive::ConeDrive()
: Node("cone_drive")
{
  last_scan_time_ = this->now();
  scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan", rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {on_scan(msg);});
  cmd_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
  control_timer_ = this->create_wall_timer(50ms, [this]() {on_timer();});
}

void ConeDrive::on_scan(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
{
  const std::vector<Point2D> points = extract_front_points(*msg);
  latest_target_ = find_widest_gap_center(points);
  latest_point_count_ = points.size();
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

  double angular_z = 0.0;
  if (latest_target_) {
    const double heading = std::atan2(latest_target_->y, latest_target_->x);
    angular_z = kp_ * heading;
  }
  publish_velocity(speed_, angular_z);
}

std::vector<Point2D> ConeDrive::extract_front_points(
  const sensor_msgs::msg::LaserScan & scan) const
{
  std::vector<Point2D> points;
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double range = scan.ranges[i];
    if (!std::isfinite(range) || range < 0.16 || range > look_distance_) {
      continue;
    }
    const double theta = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    const Point2D pt{range * std::cos(theta), range * std::sin(theta)};
    if (pt.x > 0.0) {
      points.push_back(pt);
    }
  }
  std::sort(
    points.begin(), points.end(), [](const Point2D & a, const Point2D & b) {
      return std::atan2(a.y, a.x) < std::atan2(b.y, b.x);
    });
  return points;
}

std::optional<Point2D> ConeDrive::find_widest_gap_center(
  const std::vector<Point2D> & front_points) const
{
  std::optional<Point2D> center;
  double widest_gap = min_gap_;
  for (std::size_t i = 0; i + 1 < front_points.size(); ++i) {
    const Point2D & right_pt = front_points[i];
    const Point2D & left_pt = front_points[i + 1];
    const double gap = std::hypot(right_pt.x - left_pt.x, right_pt.y - left_pt.y);
    if (gap > widest_gap) {
      widest_gap = gap;
      center = Point2D{0.5 * (right_pt.x + left_pt.x), 0.5 * (right_pt.y + left_pt.y)};
    }
  }
  return center;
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
