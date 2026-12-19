#include "crop.hpp"

#include <cstring>
#include <stdexcept>
#include <string>

namespace mm_bringup
{
namespace
{
std::size_t offset(const sensor_msgs::msg::PointCloud2 & cloud, const std::string & name)
{
  for (const auto & field : cloud.fields) {
    if (field.name == name && field.datatype == sensor_msgs::msg::PointField::FLOAT32 &&
      field.offset + sizeof(float) <= cloud.point_step)
    {
      return field.offset;
    }
  }
  throw std::runtime_error("the cloud has no field " + name + " of type float32");
}
}  // namespace

sensor_msgs::msg::PointCloud2 crop(
  const sensor_msgs::msg::PointCloud2 & cloud, const Eigen::Isometry3d & base_from_lidar, const Box3 & box)
{
  const std::array<std::size_t, 3> offsets{offset(cloud, "x"), offset(cloud, "y"), offset(cloud, "z")};
  if (cloud.is_bigendian) throw std::runtime_error("the cloud is big-endian");
  if (cloud.row_step < std::size_t{cloud.width} * cloud.point_step ||
    cloud.data.size() < std::size_t{cloud.height} * cloud.row_step)
  {
    throw std::runtime_error("the cloud's data is shorter than its size says");
  }

  sensor_msgs::msg::PointCloud2 kept;
  kept.header = cloud.header;
  kept.fields = cloud.fields;
  kept.point_step = cloud.point_step;
  kept.height = 1;
  kept.is_dense = true;
  kept.data.reserve(cloud.data.size());
  for (std::size_t row = 0; row < cloud.height; ++row) {
    for (std::size_t column = 0; column < cloud.width; ++column) {
      const auto * const data = &cloud.data[row * cloud.row_step + column * cloud.point_step];
      Eigen::Vector3f point;
      for (int i = 0; i < 3; ++i) std::memcpy(&point[i], data + offsets[i], sizeof(float));
      if (!point.allFinite() || point.isZero(0.0f)) continue;
      const Eigen::Vector3d in_base = base_from_lidar * point.cast<double>();
      if ((in_base.array() >= box.min.array()).all() && (in_base.array() <= box.max.array()).all()) continue;
      kept.data.insert(kept.data.end(), data, data + cloud.point_step);
    }
  }
  kept.row_step = kept.data.size();
  kept.width = kept.row_step / kept.point_step;
  return kept;
}
}  // namespace mm_bringup
