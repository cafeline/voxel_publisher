#include "voxel_publisher/voxel_publisher_node.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>
#include <vector>

namespace voxel_publisher {

namespace {

std_msgs::msg::ColorRGBA make_color_from_vector(const std::vector<double> & values)
{
  std_msgs::msg::ColorRGBA color;
  auto get_component = [&values](std::size_t idx) -> float {
    if (idx < values.size()) {
      return static_cast<float>(std::clamp(values[idx], 0.0, 1.0));
    }
    return idx == 3 ? 1.0f : 0.0f;
  };

  color.r = get_component(0);
  color.g = get_component(1);
  color.b = get_component(2);
  color.a = get_component(3);
  return color;
}

}  // namespace

VoxelPublisherNode::VoxelPublisherNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("voxel_publisher", options)
{
  hdf5_path_ = this->declare_parameter<std::string>("hdf5_file_path", "");
  frame_id_ = this->declare_parameter<std::string>("frame_id", "map");
  marker_topic_ = this->declare_parameter<std::string>("marker_topic", "voxel_markers");
  marker_namespace_ = this->declare_parameter<std::string>("marker_namespace", "voxel_map");
  auto color_vec = this->declare_parameter<std::vector<double>>("marker_color_rgba", {0.2, 0.6, 1.0, 0.8});
  color_ = make_color_from_vector(color_vec);

  auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
  publisher_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(marker_topic_, qos);

  try {
    load_and_publish();
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "Failed to publish voxel markers: %s", e.what());
    throw;
  }
}

void VoxelPublisherNode::load_and_publish()
{
  if (hdf5_path_.empty()) {
    throw std::runtime_error("Parameter hdf5_file_path is empty");
  }

  const auto grid = load_voxel_grid_from_hdf5(hdf5_path_);
  auto marker_array = create_marker_array(grid, frame_id_, color_, marker_namespace_);
  const auto stamp = this->now();
  for (auto & marker : marker_array.markers) {
    marker.header.stamp = stamp;
  }

  publisher_->publish(marker_array);
  RCLCPP_INFO(get_logger(), "Published %zu voxels from %s", grid.indices.size(), hdf5_path_.c_str());
}

}  // namespace voxel_publisher
