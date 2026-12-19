// load_scene: gives MoveIt the known world (the boxes of a file), a floor, and the box that the arm carries; then exits.
// Parameters: boxes_file (none: no boxes), frame (the world's, when there is no file); payload.link (empty: nothing is
// carried), payload.size, payload.center, payload.touches.
#include <algorithm>
#include <array>
#include <chrono>
#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include <rclcpp/rclcpp.hpp>
#include <stdexcept>

#include "scene.hpp"

namespace
{
using Apply = moveit_msgs::srv::ApplyPlanningScene;
using namespace std::chrono_literals;

std::array<double, 3> triple(rclcpp::Node & node, const std::string & name)
{
  const auto values = node.declare_parameter(name, std::vector<double>(3, 0.0));
  if (values.size() != 3) throw std::runtime_error(name + " has not three values");
  return {values[0], values[1], values[2]};
}

void load(const rclcpp::Node::SharedPtr & node)
{
  const auto file = node->declare_parameter("boxes_file", "none");
  const auto frame = node->declare_parameter("frame", "map");
  const auto world = file == "none" ? mm_bringup::World{frame, {}} : mm_bringup::read_boxes(file);
  mm_bringup::Payload payload;
  payload.link = node->declare_parameter("payload.link", "");
  payload.size = triple(*node, "payload.size");
  payload.center = triple(*node, "payload.center");
  payload.touches = node->declare_parameter("payload.touches", std::vector<std::string>());
  if (!payload.link.empty() && *std::min_element(payload.size.begin(), payload.size.end()) <= 0.0) {
    throw std::runtime_error("payload.size is not positive");
  }

  const auto client = node->create_client<Apply>("apply_planning_scene");
  if (!client->wait_for_service(60s)) throw std::runtime_error("move_group is not there");
  const auto request = std::make_shared<Apply::Request>();
  request->scene = mm_bringup::scene_diff(world, payload);
  auto response = client->async_send_request(request);
  if (rclcpp::spin_until_future_complete(node, response, 30s) != rclcpp::FutureReturnCode::SUCCESS ||
    !response.get()->success)
  {
    throw std::runtime_error("move_group did not take the scene");
  }
  RCLCPP_INFO(node->get_logger(), "%zu boxes, the floor%s", world.boxes.size(),
    payload.link.empty() ? "" : " and the payload");
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<rclcpp::Node>("load_scene");
  int status = 0;
  try {
    load(node);
  } catch (const std::exception & error) {
    RCLCPP_ERROR(node->get_logger(), "%s", error.what());
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
