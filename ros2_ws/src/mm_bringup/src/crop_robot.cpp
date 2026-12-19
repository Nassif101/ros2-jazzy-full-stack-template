// crop_robot: republishes the lidar's cloud (topic `cloud`) without the robot's own points (topic `cropped`).
// Parameters: frame (the base's), min and max (the corners of the box around the robot, m, in that frame).
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <rclcpp/rclcpp.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include "crop.hpp"

namespace
{
class CropRobot : public rclcpp::Node
{
public:
  CropRobot()
  : Node("crop_robot"),
    frame_(declare_parameter<std::string>("frame")),
    box_{corner("min"), corner("max")},
    publisher_(create_publisher<sensor_msgs::msg::PointCloud2>("cropped", 5)),
    subscription_(create_subscription<sensor_msgs::msg::PointCloud2>(
        "cloud", rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::PointCloud2 & cloud) { take(cloud); }))
  {
  }

private:
  Eigen::Vector3d corner(const std::string & name)
  {
    const auto values = declare_parameter<std::vector<double>>(name);
    if (values.size() != 3) throw std::runtime_error(name + " has not three values");
    return {values[0], values[1], values[2]};
  }

  void take(const sensor_msgs::msg::PointCloud2 & cloud)
  {
    try {
      // The lidar is fixed to the base, so the newest pose is the right one for every cloud.
      const auto pose = tf2::transformToEigen(buffer_.lookupTransform(frame_, cloud.header.frame_id, tf2::TimePointZero));
      publisher_->publish(mm_bringup::crop(cloud, pose, box_));
    } catch (const std::exception & error) {  // no pose yet, or a cloud that cannot be read
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "no cloud: %s", error.what());
    }
  }

  const std::string frame_;
  const mm_bringup::Box3 box_;
  tf2_ros::Buffer buffer_{get_clock()};
  tf2_ros::TransformListener listener_{buffer_};
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CropRobot>());
  rclcpp::shutdown();
}
