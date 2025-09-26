#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "voxel_publisher/voxel_publisher_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<voxel_publisher::VoxelPublisherNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

