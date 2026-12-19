// Takes the robot's own points out of a lidar's cloud.
#pragma once

#include <Eigen/Geometry>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace mm_bringup
{
struct Box3
{
  Eigen::Vector3d min, max;
};

/// The cloud without the points in the box, which is in the base frame, and without rays that hit nothing (NaN, or the
/// lidar itself). The fields x, y and z may lie anywhere in a point; the other fields stay. `base_from_lidar` is the
/// lidar's pose in the base frame. Throws std::runtime_error for a cloud that cannot be read.
sensor_msgs::msg::PointCloud2 crop(
  const sensor_msgs::msg::PointCloud2 & cloud, const Eigen::Isometry3d & base_from_lidar, const Box3 & box);
}  // namespace mm_bringup
