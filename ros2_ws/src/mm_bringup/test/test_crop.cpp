#include <gtest/gtest.h>

#include <cstring>
#include <limits>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <vector>

#include "../src/crop.hpp"

namespace
{
using Points = std::vector<std::array<float, 3>>;

// A cloud with its fields in the given order, as some lidars' drivers publish them.
sensor_msgs::msg::PointCloud2 cloud(const std::vector<std::string> & order, const Points & points)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id = "lidar";
  cloud.height = 1;
  cloud.width = points.size();
  cloud.point_step = 4 * order.size();
  cloud.row_step = cloud.point_step * cloud.width;
  cloud.data.resize(cloud.row_step);
  for (std::size_t f = 0; f < order.size(); ++f) {
    sensor_msgs::msg::PointField field;
    field.name = order[f];
    field.offset = 4 * f;
    field.datatype = sensor_msgs::msg::PointField::FLOAT32;
    field.count = 1;
    cloud.fields.push_back(field);
    for (std::size_t i = 0; i < points.size(); ++i) {
      const float value = order[f] == "x" ? points[i][0] : order[f] == "y" ? points[i][1] : order[f] == "z" ?
        points[i][2] : 7.0f;
      std::memcpy(&cloud.data[i * cloud.point_step + field.offset], &value, 4);
    }
  }
  return cloud;
}

Points read(const sensor_msgs::msg::PointCloud2 & cloud)
{
  Points points;
  sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
  for (; x != x.end(); ++x, ++y, ++z) points.push_back({*x, *y, *z});
  return points;
}

const mm_bringup::Box3 kBox{{-1.0, -0.5, 0.0}, {1.0, 0.5, 2.0}};
// The lidar sits 0.4 m above the base frame's origin, 0.2 m ahead of it.
const Eigen::Isometry3d kMount(Eigen::Translation3d(0.2, 0.0, 0.4));
}  // namespace

class Crop : public ::testing::TestWithParam<std::vector<std::string>> {};

TEST_P(Crop, OnlyThePointsInTheBoxGo)
{
  const Points outside{{0.9f, 0.0f, 0.0f}, {0.0f, 0.6f, 0.0f}, {0.0f, 0.0f, 1.7f}, {0.5f, 0.1f, -0.5f}, {-5.0f, 3.0f, 1.0f}};
  Points all{{0.7f, 0.0f, 0.0f}, {-1.1f, -0.4f, 1.5f}};  // in the box, as seen from the base
  all.insert(all.end(), outside.begin(), outside.end());
  all.push_back({0.0f, 0.45f, -0.3f});
  const auto cropped = mm_bringup::crop(cloud(GetParam(), all), kMount, kBox);
  EXPECT_EQ(read(cropped), outside);
  EXPECT_EQ(cropped.header.frame_id, "lidar");  // the costmaps clear along the rays from the lidar
  EXPECT_EQ(cropped.width, outside.size());
  EXPECT_EQ(cropped.data.size(), cropped.row_step);
}

INSTANTIATE_TEST_SUITE_P(
  Layouts, Crop, ::testing::Values(
    std::vector<std::string>{"x", "y", "z"}, std::vector<std::string>{"y", "z", "x", "intensity"},
    std::vector<std::string>{"intensity", "x", "y", "z", "ring"}));

TEST(CropCloud, RaysWithoutAReturnGo)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const Points points{{0.0f, 0.0f, 0.0f}, {nan, 1.0f, 1.0f}, {3.0f, 0.0f, 0.0f}};
  const mm_bringup::Box3 elsewhere{{10.0, 10.0, 10.0}, {11.0, 11.0, 11.0}};
  EXPECT_EQ(read(mm_bringup::crop(cloud({"x", "y", "z"}, points), kMount, elsewhere)), (Points{{3.0f, 0.0f, 0.0f}}));
}

TEST(CropCloud, NothingLeftAndNothingThere)
{
  EXPECT_EQ(mm_bringup::crop(cloud({"x", "y", "z"}, {{0.1f, 0.0f, 0.0f}}), kMount, kBox).width, 0u);
  EXPECT_EQ(mm_bringup::crop(cloud({"x", "y", "z"}, {}), kMount, kBox).width, 0u);
}

TEST(CropCloud, ACloudThatCannotBeReadIsRefused)
{
  const Points points{{3.0f, 0.0f, 0.0f}, {4.0f, 0.0f, 0.0f}};
  EXPECT_THROW(mm_bringup::crop(cloud({"x", "y"}, points), kMount, kBox), std::runtime_error);
  auto broken = cloud({"x", "y", "z"}, points);
  broken.data.resize(13);
  EXPECT_THROW(mm_bringup::crop(broken, kMount, kBox), std::runtime_error);
  broken = cloud({"x", "y", "z"}, points);
  broken.fields[1].datatype = sensor_msgs::msg::PointField::FLOAT64;
  EXPECT_THROW(mm_bringup::crop(broken, kMount, kBox), std::runtime_error);
  broken = cloud({"x", "y", "z"}, points);
  broken.is_bigendian = true;
  EXPECT_THROW(mm_bringup::crop(broken, kMount, kBox), std::runtime_error);
}
