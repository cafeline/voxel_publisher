cmake_minimum_required(VERSION 3.8)
project(voxel_publisher)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(HDF5 REQUIRED COMPONENTS C HL)

add_library(voxel_publisher_lib
  src/hdf5_loader.cpp
  src/voxel_publisher_node.cpp)
target_include_directories(voxel_publisher_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${HDF5_INCLUDE_DIRS})
target_compile_features(voxel_publisher_lib PUBLIC cxx_std_17)
ament_target_dependencies(voxel_publisher_lib rclcpp std_msgs geometry_msgs visualization_msgs)
target_link_libraries(voxel_publisher_lib ${HDF5_C_LIBRARIES} ${HDF5_HL_LIBRARIES})

add_executable(voxel_publisher src/voxel_publisher.cpp)
target_link_libraries(voxel_publisher PRIVATE voxel_publisher_lib)
target_compile_features(voxel_publisher PUBLIC c_std_99 cxx_std_17)

install(TARGETS voxel_publisher voxel_publisher_lib
  EXPORT export_voxel_publisher
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_hdf5_loader test/test_hdf5_loader.cpp)
  target_link_libraries(test_hdf5_loader voxel_publisher_lib)

  ament_add_gtest(test_voxel_publisher_node test/test_voxel_publisher_node.cpp)
  target_link_libraries(test_voxel_publisher_node voxel_publisher_lib)
endif()

ament_export_targets(export_voxel_publisher HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp std_msgs geometry_msgs visualization_msgs)

ament_package()
