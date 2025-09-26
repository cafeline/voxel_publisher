#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <filesystem>
#include <memory>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "voxel_publisher/voxel_publisher_node.hpp"
#include "hdf5_test_utils.hpp"

using namespace std::chrono_literals;

TEST(VoxelPublisherNodeTest, PublishesMarkerArrayOnceLoaded) {
  const auto path = make_temp_hdf5_path("voxel_publisher_node_test");
  const float voxel_size = 0.5f;
  const std::array<float, 3> origin{0.0f, 0.0f, 0.0f};
  const std::array<uint32_t, 3> dims{4U, 4U, 4U};
  const std::vector<std::array<int32_t, 3>> occupied{
    {1, 2, 3}
  };

  create_test_raw_voxel_grid(path, voxel_size, origin, occupied, dims);

  int argc = 0;
  char ** argv = nullptr;
  if (!rclcpp::ok()) {
    rclcpp::init(argc, argv);
  }

  auto options = rclcpp::NodeOptions()
    .append_parameter_override("hdf5_file_path", path)
    .append_parameter_override("marker_topic", "test_voxel_markers");
  auto node = std::make_shared<voxel_publisher::VoxelPublisherNode>(options);

  auto listener = std::make_shared<rclcpp::Node>("test_voxel_listener");
  visualization_msgs::msg::MarkerArray::SharedPtr received;
  auto sub = listener->create_subscription<visualization_msgs::msg::MarkerArray>(
    "test_voxel_markers", rclcpp::QoS(10).reliable().transient_local(),
    [&received](const visualization_msgs::msg::MarkerArray::SharedPtr msg) {
      received = msg;
    });

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(listener);

  auto start = std::chrono::steady_clock::now();
  while (!received && std::chrono::steady_clock::now() - start < 2s) {
    exec.spin_some();
    std::this_thread::sleep_for(10ms);
  }

  exec.remove_node(listener);
  exec.remove_node(node);

  EXPECT_NE(received, nullptr);
  ASSERT_TRUE(received);
  ASSERT_FALSE(received->markers.empty());
  EXPECT_EQ(received->markers.front().points.size(), occupied.size());

  std::filesystem::remove(path);
  rclcpp::shutdown();
}
