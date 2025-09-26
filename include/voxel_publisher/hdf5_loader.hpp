#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include <std_msgs/msg/color_rgba.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace voxel_publisher {

struct VoxelGrid {
  float voxel_size{0.0f};
  std::array<float, 3> origin{0.0f, 0.0f, 0.0f};
  std::vector<std::array<int32_t, 3>> indices;
};

VoxelGrid load_voxel_grid_from_hdf5(const std::string & path);

visualization_msgs::msg::MarkerArray create_marker_array(
  const VoxelGrid & grid,
  const std::string & frame_id,
  const std_msgs::msg::ColorRGBA & color,
  const std::string & namespace_id = "voxel_map");

}  // namespace voxel_publisher

