#include "voxel_publisher/hdf5_loader.hpp"

#include <filesystem>
#include <stdexcept>
#include <vector>

#include <hdf5.h>

#include <geometry_msgs/msg/point.hpp>

namespace voxel_publisher {

namespace {

template<herr_t (*Closer)(hid_t)>
struct H5Handle {
  explicit H5Handle(hid_t id_in) : id(id_in) {}
  ~H5Handle() { reset(); }
  H5Handle(const H5Handle &) = delete;
  H5Handle & operator=(const H5Handle &) = delete;
  H5Handle(H5Handle && other) noexcept : id(other.id) { other.id = -1; }
  H5Handle & operator=(H5Handle && other) noexcept
  {
    if (this != &other) {
      reset();
      id = other.id;
      other.id = -1;
    }
    return *this;
  }

  void reset()
  {
    if (id >= 0) {
      Closer(id);
      id = -1;
    }
  }

  [[nodiscard]] bool valid() const { return id >= 0; }

  hid_t id{-1};
};

using FileHandle = H5Handle<H5Fclose>;
using GroupHandle = H5Handle<H5Gclose>;
using DatasetHandle = H5Handle<H5Dclose>;
using DataspaceHandle = H5Handle<H5Sclose>;

float read_scalar_float(hid_t group, const char * name)
{
  DatasetHandle dataset{H5Dopen2(group, name, H5P_DEFAULT)};
  if (!dataset.valid()) {
    throw std::runtime_error(std::string("Missing dataset: ") + name);
  }

  float value = 0.0f;
  if (H5Dread(dataset.id, H5T_NATIVE_FLOAT, H5S_ALL, H5S_ALL, H5P_DEFAULT, &value) < 0) {
    throw std::runtime_error(std::string("Failed to read dataset: ") + name);
  }
  return value;
}

std::array<float, 3> read_vector3_float(hid_t group, const char * name)
{
  DatasetHandle dataset{H5Dopen2(group, name, H5P_DEFAULT)};
  if (!dataset.valid()) {
    throw std::runtime_error(std::string("Missing dataset: ") + name);
  }

  DataspaceHandle space{H5Dget_space(dataset.id)};
  if (!space.valid()) {
    throw std::runtime_error(std::string("Missing dataspace for: ") + name);
  }

  const int ndims = H5Sget_simple_extent_ndims(space.id);
  if (ndims != 1) {
    throw std::runtime_error(std::string("Unexpected dimension for: ") + name);
  }

  hsize_t dims = 0;
  if (H5Sget_simple_extent_dims(space.id, &dims, nullptr) < 0 || dims != 3) {
    throw std::runtime_error(std::string("Unexpected size for: ") + name);
  }

  std::array<float, 3> value{};
  if (H5Dread(dataset.id, H5T_NATIVE_FLOAT, H5S_ALL, H5S_ALL, H5P_DEFAULT, value.data()) < 0) {
    throw std::runtime_error(std::string("Failed to read dataset: ") + name);
  }
  return value;
}

std::vector<std::array<int32_t, 3>> read_indices(hid_t group, const char * name)
{
  DatasetHandle dataset{H5Dopen2(group, name, H5P_DEFAULT)};
  if (!dataset.valid()) {
    throw std::runtime_error(std::string("Missing dataset: ") + name);
  }

  DataspaceHandle space{H5Dget_space(dataset.id)};
  if (!space.valid()) {
    throw std::runtime_error(std::string("Missing dataspace for: ") + name);
  }

  const int ndims = H5Sget_simple_extent_ndims(space.id);
  if (ndims != 2) {
    throw std::runtime_error(std::string("Unexpected dimension for: ") + name);
  }

  hsize_t dims[2] = {0, 0};
  if (H5Sget_simple_extent_dims(space.id, dims, nullptr) < 0) {
    throw std::runtime_error(std::string("Failed to query size for: ") + name);
  }

  if (dims[1] != 3) {
    throw std::runtime_error(std::string("Unexpected column count for: ") + name);
  }

  std::vector<std::array<int32_t, 3>> values(dims[0]);
  if (dims[0] > 0) {
    if (H5Dread(dataset.id, H5T_NATIVE_INT32, H5S_ALL, H5S_ALL, H5P_DEFAULT, values.data()) < 0) {
      throw std::runtime_error(std::string("Failed to read dataset: ") + name);
    }
  }

  return values;
}

}  // namespace

VoxelGrid load_voxel_grid_from_hdf5(const std::string & path)
{
  if (path.empty()) {
    throw std::invalid_argument("HDF5 file path is empty");
  }

  if (!std::filesystem::exists(path)) {
    throw std::runtime_error("HDF5 file does not exist: " + path);
  }

  FileHandle file{H5Fopen(path.c_str(), H5F_ACC_RDONLY, H5P_DEFAULT)};
  if (!file.valid()) {
    throw std::runtime_error("Failed to open HDF5 file: " + path);
  }

  GroupHandle group{H5Gopen(file.id, "/raw_voxel_grid", H5P_DEFAULT)};
  if (!group.valid()) {
    throw std::runtime_error("HDF5 file missing /raw_voxel_grid group: " + path);
  }

  VoxelGrid grid;
  grid.voxel_size = read_scalar_float(group.id, "voxel_size");
  if (grid.voxel_size <= 0.0f) {
    throw std::runtime_error("Voxel size must be positive");
  }

  grid.origin = read_vector3_float(group.id, "origin");
  grid.indices = read_indices(group.id, "occupied_voxels");

  return grid;
}

visualization_msgs::msg::MarkerArray create_marker_array(
  const VoxelGrid & grid,
  const std::string & frame_id,
  const std_msgs::msg::ColorRGBA & color,
  const std::string & namespace_id)
{
  visualization_msgs::msg::MarkerArray array;
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = frame_id;
  marker.ns = namespace_id;
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::CUBE_LIST;
  marker.action = visualization_msgs::msg::Marker::ADD;
  const float scale = grid.voxel_size > 0.0f ? grid.voxel_size : 1.0f;
  marker.scale.x = scale;
  marker.scale.y = scale;
  marker.scale.z = scale;
  marker.pose.orientation.w = 1.0;

  marker.points.reserve(grid.indices.size());
  marker.colors.reserve(grid.indices.size());

  for (const auto & index : grid.indices) {
    geometry_msgs::msg::Point point;
    point.x = static_cast<double>(grid.origin[0] + (static_cast<float>(index[0]) + 0.5f) * grid.voxel_size);
    point.y = static_cast<double>(grid.origin[1] + (static_cast<float>(index[1]) + 0.5f) * grid.voxel_size);
    point.z = static_cast<double>(grid.origin[2] + (static_cast<float>(index[2]) + 0.5f) * grid.voxel_size);
    marker.points.push_back(point);

    marker.colors.push_back(color);
  }

  array.markers.push_back(std::move(marker));
  return array;
}

}  // namespace voxel_publisher
