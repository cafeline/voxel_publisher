#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <filesystem>
#include <vector>

#include <geometry_msgs/msg/point.hpp>

#include "voxel_publisher/hdf5_loader.hpp"
#include "hdf5_test_utils.hpp"

namespace {

std_msgs::msg::ColorRGBA make_color(float r, float g, float b, float a) {
  std_msgs::msg::ColorRGBA color;
  color.r = r;
  color.g = g;
  color.b = b;
  color.a = a;
  return color;
}

}  // namespace

TEST(Hdf5LoaderTest, LoadSimpleRawGrid) {
  const auto path = make_temp_hdf5_path("voxel_publisher_test");
  const float voxel_size = 0.25f;
  const std::array<float, 3> origin{1.0f, -2.0f, 0.5f};
  const std::array<uint32_t, 3> dims{10U, 12U, 8U};
  const std::vector<std::array<int32_t, 3>> occupied{
    {0, 0, 0},
    {3, 4, 5},
    {9, 0, 7}
  };

  create_test_raw_voxel_grid(path, voxel_size, origin, occupied, dims);

  const auto grid = voxel_publisher::load_voxel_grid_from_hdf5(path);

  EXPECT_FLOAT_EQ(grid.voxel_size, voxel_size);
  EXPECT_EQ(grid.indices.size(), occupied.size());
  ASSERT_FALSE(grid.indices.empty());
  EXPECT_EQ(grid.indices.front()[0], occupied.front()[0]);
  EXPECT_EQ(grid.indices.front()[1], occupied.front()[1]);
  EXPECT_EQ(grid.indices.front()[2], occupied.front()[2]);

  auto marker_array = voxel_publisher::create_marker_array(grid, "map", make_color(0.1f, 0.2f, 0.3f, 1.0f), "test_ns");
  ASSERT_EQ(marker_array.markers.size(), 1u);
  const auto & marker = marker_array.markers.front();
  EXPECT_EQ(marker.header.frame_id, "map");
  EXPECT_EQ(marker.type, visualization_msgs::msg::Marker::CUBE_LIST);
  EXPECT_FLOAT_EQ(marker.scale.x, voxel_size);
  EXPECT_FLOAT_EQ(marker.scale.y, voxel_size);
  EXPECT_FLOAT_EQ(marker.scale.z, voxel_size);
  EXPECT_EQ(marker.points.size(), occupied.size());
  ASSERT_FALSE(marker.points.empty());

  const auto expected_x = origin[0] + (occupied.front()[0] + 0.5f) * voxel_size;
  const auto expected_y = origin[1] + (occupied.front()[1] + 0.5f) * voxel_size;
  const auto expected_z = origin[2] + (occupied.front()[2] + 0.5f) * voxel_size;

  EXPECT_NEAR(marker.points.front().x, expected_x, 1e-5);
  EXPECT_NEAR(marker.points.front().y, expected_y, 1e-5);
  EXPECT_NEAR(marker.points.front().z, expected_z, 1e-5);
  EXPECT_NEAR(marker.colors.front().r, 0.1f, 1e-6);
  EXPECT_NEAR(marker.colors.front().a, 1.0f, 1e-6);

  std::filesystem::remove(path);
}

