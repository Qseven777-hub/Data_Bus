#include <rclcpp/rclcpp.hpp>
#include "camera_dev/camera_node.h"

#include <cstdlib>
#include <exception>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("camera_dev_node");
  int exit_code = EXIT_SUCCESS;
  try {
    camera_dev::CameraNode camera(node);
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(node->get_logger(), "Camera node failed: %s", e.what());
    exit_code = EXIT_FAILURE;
  }
  rclcpp::shutdown();
  return exit_code;
}
