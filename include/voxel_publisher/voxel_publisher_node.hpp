#pragma once

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "voxel_publisher/hdf5_loader.hpp"

namespace voxel_publisher {

class VoxelPublisherNode : public rclcpp::Node {
public:
  explicit VoxelPublisherNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void load_and_publish();

  std::string hdf5_path_;
  std::string frame_id_;
  std::string marker_topic_;
  std::string marker_namespace_;
  std_msgs::msg::ColorRGBA color_;

  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr publisher_;
};

}  // namespace voxel_publisher
