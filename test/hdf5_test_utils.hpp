#pragma once

#include <array>
#include <chrono>
#include <filesystem>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <hdf5.h>
#include <stdexcept>

inline std::string make_temp_hdf5_path(const std::string & prefix) {
  auto temp_dir = std::filesystem::temp_directory_path();
  auto now = std::chrono::high_resolution_clock::now().time_since_epoch().count();
  std::ostringstream oss;
  oss << prefix << "_" << now << "_" << std::rand();
  auto path = temp_dir / (oss.str() + ".h5");
  return path.string();
}

inline void create_test_raw_voxel_grid(
  const std::string & path,
  float voxel_size,
  const std::array<float, 3> & origin,
  const std::vector<std::array<int32_t, 3>> & occupied_voxels,
  const std::array<uint32_t, 3> & dimensions)
{
  if (std::filesystem::exists(path)) {
    std::filesystem::remove(path);
  }

  hid_t file = H5Fcreate(path.c_str(), H5F_ACC_TRUNC, H5P_DEFAULT, H5P_DEFAULT);
  if (file < 0) {
    throw std::runtime_error("Failed to create test HDF5 file");
  }

  hid_t group = H5Gcreate2(file, "/raw_voxel_grid", H5P_DEFAULT, H5P_DEFAULT, H5P_DEFAULT);
  if (group < 0) {
    H5Fclose(file);
    throw std::runtime_error("Failed to create raw_voxel_grid group");
  }

  // dimensions dataset (3)
  {
    hsize_t dims = 3;
    hid_t space = H5Screate_simple(1, &dims, nullptr);
    hid_t ds = H5Dcreate2(group, "dimensions", H5T_NATIVE_UINT32, space, H5P_DEFAULT, H5P_DEFAULT, H5P_DEFAULT);
    if (ds < 0) {
      H5Sclose(space);
      H5Gclose(group);
      H5Fclose(file);
      throw std::runtime_error("Failed to create dimensions dataset");
    }
    uint32_t buffer[3] = {dimensions[0], dimensions[1], dimensions[2]};
    H5Dwrite(ds, H5T_NATIVE_UINT32, H5S_ALL, H5S_ALL, H5P_DEFAULT, buffer);
    H5Dclose(ds);
    H5Sclose(space);
  }

  // voxel_size dataset (scalar)
  {
    hsize_t dims = 1;
    hid_t space = H5Screate_simple(1, &dims, nullptr);
    hid_t ds = H5Dcreate2(group, "voxel_size", H5T_NATIVE_FLOAT, space, H5P_DEFAULT, H5P_DEFAULT, H5P_DEFAULT);
    if (ds < 0) {
      H5Sclose(space);
      H5Gclose(group);
      H5Fclose(file);
      throw std::runtime_error("Failed to create voxel_size dataset");
    }
    float value = voxel_size;
    H5Dwrite(ds, H5T_NATIVE_FLOAT, H5S_ALL, H5S_ALL, H5P_DEFAULT, &value);
    H5Dclose(ds);
    H5Sclose(space);
  }

  // origin dataset (3)
  {
    hsize_t dims = 3;
    hid_t space = H5Screate_simple(1, &dims, nullptr);
    hid_t ds = H5Dcreate2(group, "origin", H5T_NATIVE_FLOAT, space, H5P_DEFAULT, H5P_DEFAULT, H5P_DEFAULT);
    if (ds < 0) {
      H5Sclose(space);
      H5Gclose(group);
      H5Fclose(file);
      throw std::runtime_error("Failed to create origin dataset");
    }
    float buffer[3] = {origin[0], origin[1], origin[2]};
    H5Dwrite(ds, H5T_NATIVE_FLOAT, H5S_ALL, H5S_ALL, H5P_DEFAULT, buffer);
    H5Dclose(ds);
    H5Sclose(space);
  }

  // occupied_voxels dataset (N x 3)
  {
    hsize_t dims[2] = {occupied_voxels.size(), 3};
    hid_t space = H5Screate_simple(2, dims, nullptr);
    hid_t ds = H5Dcreate2(group, "occupied_voxels", H5T_NATIVE_INT32, space, H5P_DEFAULT, H5P_DEFAULT, H5P_DEFAULT);
    if (ds < 0) {
      H5Sclose(space);
      H5Gclose(group);
      H5Fclose(file);
      throw std::runtime_error("Failed to create occupied_voxels dataset");
    }
    if (!occupied_voxels.empty()) {
      H5Dwrite(ds, H5T_NATIVE_INT32, H5S_ALL, H5S_ALL, H5P_DEFAULT, occupied_voxels.data());
    }
    H5Dclose(ds);
    H5Sclose(space);
  }

  H5Gclose(group);
  H5Fclose(file);
}
