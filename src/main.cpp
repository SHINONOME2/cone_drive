// Copyright 2026 ritb04

#include <memory>

#include "cone_drive/cone_drive.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cone_drive::ConeDrive>());
  rclcpp::shutdown();
  return 0;
}
