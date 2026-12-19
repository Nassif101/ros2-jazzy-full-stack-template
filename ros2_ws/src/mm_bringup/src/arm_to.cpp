// arm_to <pose>: plans to a named pose of the SRDF and executes the plan. A start for programs of your own.
// Parameters: group ("arm"), speed (0.5, of the joint limits), planning_time (5.0 s).
// Exit code: 0 the arm is there, 1 it is not, 2 no such pose. Ctrl-C stops the arm.
#include <algorithm>
#include <atomic>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit_msgs/action/move_group.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <stdexcept>
#include <string>
#include <thread>

namespace
{
std::atomic<int> interrupts{0};

using moveit::planning_interface::MoveGroupInterface;

int move(const rclcpp::Node::SharedPtr & node, const std::string & pose)
{
  const auto group = node->declare_parameter("group", "arm");
  const auto speed = node->declare_parameter("speed", 0.5);
  const auto planning_time = node->declare_parameter("planning_time", 5.0);
  // Asked for here because MoveGroupInterface aborts the program when move_group is missing.
  const auto server = rclcpp_action::create_client<moveit_msgs::action::MoveGroup>(node, "move_action");
  for (int i = 0; !server->wait_for_action_server(std::chrono::milliseconds(500)); ++i) {
    if (i == 20 || interrupts > 0) throw std::runtime_error("move_group is not there");
  }
  MoveGroupInterface arm(node, group);

  const auto poses = arm.getNamedTargets();
  if (std::find(poses.begin(), poses.end(), pose) == poses.end()) {
    std::cerr << "no pose " << pose << "; there are:";
    for (const auto & name : poses) std::cerr << " " << name;
    std::cerr << std::endl;
    return 2;
  }
  arm.setNamedTarget(pose);
  arm.setMaxVelocityScalingFactor(speed);
  arm.setMaxAccelerationScalingFactor(speed);
  arm.setPlanningTime(planning_time);
  // plan() and execute() return only when move_group answers: so another thread stops the arm, and ends the program when
  // move_group is gone. One stop for each Ctrl-C: one that comes before move_group has started the motion has no effect.
  std::atomic<bool> done{false};
  std::thread watch([&] {
      for (int stops = 0; !done; std::this_thread::sleep_for(std::chrono::milliseconds(50))) {
        if (interrupts > stops) {
          stops = interrupts;
          arm.stop();
        }
        if (!server->action_server_is_ready()) {
          std::cerr << "arm_to: move_group is gone" << std::endl;
          std::_Exit(1);
        }
      }
    });
  const std::shared_ptr<void> end(nullptr, [&](void *) { done = true; watch.join(); });  // also after an exception
  MoveGroupInterface::Plan plan;
  const bool arrived = arm.plan(plan) && interrupts == 0 && arm.execute(plan);
  if (!arrived) return 1;
  std::cout << "the arm is at " << pose << std::endl;
  return 0;
}
}  // namespace

int main(int argc, char ** argv)
{
  // Not ROS's own handler: it would cut the connection to move_group, and the arm would go on.
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  for (const int signal : {SIGINT, SIGTERM}) std::signal(signal, [](int) { ++interrupts; });
  const auto arguments = rclcpp::remove_ros_arguments(argc, argv);
  if (arguments.size() != 2) {
    std::cerr << "usage: arm_to <named pose>" << std::endl;
    return 2;
  }
  int status = 1;
  try {
    status = move(std::make_shared<rclcpp::Node>("arm_to"), arguments[1]);
  } catch (const std::exception & error) {
    std::cerr << "arm_to: " << error.what() << std::endl;
  }
  rclcpp::shutdown();
  return status;
}
