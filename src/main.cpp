// Copyright 2026 ritb04

#include <memory>

#include "cone_drive/cone_drive.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<cone_drive::ConeDrive>();
  node->get_node_base_interface()->get_context()->add_pre_shutdown_callback(
    [node]() {node->stop_robot();});
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}