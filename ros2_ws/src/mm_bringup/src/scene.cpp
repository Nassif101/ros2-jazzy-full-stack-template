#include "scene.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>

namespace mm_bringup
{
namespace
{
constexpr double kFloorSize = 200.0, kFloorThickness = 0.1, kFloorTop = -0.02;  // m

std::array<double, 3> triple(const YAML::Node & node, const char * key)
{
  const auto values = node[key].as<std::array<double, 3>>();
  for (const double value : values) {
    if (!std::isfinite(value)) throw std::runtime_error("is not finite");
  }
  return values;
}

moveit_msgs::msg::CollisionObject object(
  const std::string & id, const std::string & frame, const std::array<double, 3> & center,
  const std::array<double, 3> & size, double yaw = 0.0)
{
  moveit_msgs::msg::CollisionObject object;
  object.id = id;
  object.header.frame_id = frame;
  object.operation = moveit_msgs::msg::CollisionObject::ADD;
  object.pose.position.x = center[0];
  object.pose.position.y = center[1];
  object.pose.position.z = center[2];
  object.pose.orientation.z = std::sin(yaw / 2.0);
  object.pose.orientation.w = std::cos(yaw / 2.0);
  object.primitives.resize(1);
  object.primitives[0].type = shape_msgs::msg::SolidPrimitive::BOX;
  object.primitives[0].dimensions = {size[0], size[1], size[2]};
  object.primitive_poses.resize(1);
  return object;
}
}  // namespace

World read_boxes(const std::string & file)
{
  World world;
  YAML::Node root;
  try {
    root = YAML::LoadFile(file);
    world.frame_id = root["frame_id"].as<std::string>();
  } catch (const YAML::Exception & error) {
    throw std::runtime_error(file + ": frame_id: " + error.what());
  }
  if (!root["boxes"].IsSequence()) throw std::runtime_error(file + ": boxes: is not a list");
  std::set<std::string> names{"floor", "payload"};  // those that scene_diff adds
  for (std::size_t i = 0; i < root["boxes"].size(); ++i) {
    const YAML::Node node = root["boxes"][i];
    const char * key = "name";
    try {
      Box box;
      box.name = node[key].as<std::string>();
      if (!names.insert(box.name).second) throw std::runtime_error(box.name + " is there already");
      key = "center";
      box.center = triple(node, key);
      key = "size";
      box.size = triple(node, key);
      if (*std::min_element(box.size.begin(), box.size.end()) <= 0.0) throw std::runtime_error("is not positive");
      key = "yaw";
      box.yaw = node[key] ? node[key].as<double>() : 0.0;
      if (!std::isfinite(box.yaw)) throw std::runtime_error("is not finite");
      world.boxes.push_back(box);
    } catch (const std::runtime_error & error) {  // YAML's exceptions too
      throw std::runtime_error(file + ": box " + std::to_string(i) + ": " + key + ": " + error.what());
    }
  }
  return world;
}

moveit_msgs::msg::PlanningScene scene_diff(const World & world, const Payload & payload)
{
  moveit_msgs::msg::PlanningScene scene;
  scene.is_diff = true;
  scene.robot_state.is_diff = true;
  for (const Box & box : world.boxes) {
    scene.world.collision_objects.push_back(object(box.name, world.frame_id, box.center, box.size, box.yaw));
  }
  // Below the wheels, so that they do not touch it.
  scene.world.collision_objects.push_back(object(
    "floor", world.frame_id, {0.0, 0.0, kFloorTop - kFloorThickness / 2.0}, {kFloorSize, kFloorSize, kFloorThickness}));
  if (!payload.link.empty()) {
    moveit_msgs::msg::AttachedCollisionObject attached;
    attached.link_name = payload.link;
    attached.touch_links = payload.touches;
    attached.object = object("payload", payload.link, payload.center, payload.size);
    scene.robot_state.attached_collision_objects.push_back(attached);
  }
  return scene;
}
}  // namespace mm_bringup
