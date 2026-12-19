// The world around the arm as MoveIt's planning scene.
#pragma once

#include <array>
#include <moveit_msgs/msg/planning_scene.hpp>
#include <string>
#include <vector>

namespace mm_bringup
{
struct Box
{
  std::string name;
  std::array<double, 3> center{}, size{};
  double yaw = 0.0;
};

struct World
{
  std::string frame_id;
  std::vector<Box> boxes;
};

/// A box that the arm carries, in the frame of the link that holds it. Without a link there is none.
struct Payload
{
  std::string link;
  std::array<double, 3> size{}, center{};
  std::vector<std::string> touches;  ///< the links it may touch
};

/// Reads `frame_id` and `boxes: [{name, center: [x, y, z], size: [x, y, z], yaw}]` (m, rad; yaw is optional).
/// Throws std::runtime_error, with the file and the box, for what cannot be used.
World read_boxes(const std::string & file);

/// A diff that adds the boxes, a floor just below the wheels, and the payload.
moveit_msgs::msg::PlanningScene scene_diff(const World & world, const Payload & payload);
}  // namespace mm_bringup
