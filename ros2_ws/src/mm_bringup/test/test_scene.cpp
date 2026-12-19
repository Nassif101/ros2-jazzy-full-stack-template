#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <string>

#include "../src/scene.hpp"

namespace
{
std::string file(const std::string & text)
{
  const std::string path = ::testing::TempDir() + "scene_boxes.yaml";
  std::ofstream(path) << text;
  return path;
}

const mm_bringup::Payload kPanel{"tool0", {1.2, 1.2, 0.04}, {0.0, 0.0, 0.035}, {"tool0", "wrist_3_link"}};

void expect_refused(const std::string & box, const std::string & what)
{
  const auto path = file("frame_id: map\nboxes:\n- {name: good, center: [0, 0, 1], size: [1, 1, 1]}\n- " + box + "\n");
  try {
    mm_bringup::read_boxes(path);
    FAIL() << "not refused: " << box;
  } catch (const std::runtime_error & error) {
    const std::string message = error.what();
    EXPECT_NE(message.find(path), std::string::npos) << message;
    EXPECT_NE(message.find("box 1"), std::string::npos) << message;
    EXPECT_NE(message.find(what), std::string::npos) << message;
  }
}
}  // namespace

TEST(Scene, BoxesBecomeObjectsOfTheWorld)
{
  const auto world = mm_bringup::read_boxes(file(
    "frame_id: site\n"
    "boxes:\n"
    "- {name: wall, center: [1.0, 2.0, 0.5], size: [4.0, 0.2, 1.0], yaw: 1.5708}\n"
    "- {name: post, center: [3.0, 0.0, 1.0], size: [0.1, 0.1, 2.0]}\n"));
  EXPECT_EQ(world.frame_id, "site");
  const auto scene = mm_bringup::scene_diff(world, kPanel);
  EXPECT_TRUE(scene.is_diff);
  EXPECT_TRUE(scene.robot_state.is_diff);

  const auto & objects = scene.world.collision_objects;
  ASSERT_EQ(objects.size(), 3u);
  EXPECT_EQ(objects[0].id, "wall");
  EXPECT_EQ(objects[0].header.frame_id, "site");
  EXPECT_DOUBLE_EQ(objects[0].pose.position.y, 2.0);
  EXPECT_NEAR(objects[0].pose.orientation.z, std::sin(1.5708 / 2), 1e-9);
  EXPECT_NEAR(objects[0].pose.orientation.w, std::cos(1.5708 / 2), 1e-9);
  EXPECT_DOUBLE_EQ(objects[0].primitives.at(0).dimensions.at(0), 4.0);
  EXPECT_DOUBLE_EQ(objects[1].pose.orientation.w, 1.0);
}

TEST(Scene, TheFloorStaysClearOfTheWheels)
{
  const auto scene = mm_bringup::scene_diff({"map", {}}, kPanel);
  ASSERT_EQ(scene.world.collision_objects.size(), 1u);
  const auto & floor = scene.world.collision_objects[0];
  EXPECT_EQ(floor.id, "floor");
  const double top = floor.pose.position.z + floor.primitives.at(0).dimensions.at(2) / 2.0;
  EXPECT_LT(top, 0.0);
  EXPECT_GT(top, -0.05);
}

TEST(Scene, ThePayloadIsAttachedToItsLink)
{
  const auto scene = mm_bringup::scene_diff({"map", {}}, kPanel);
  ASSERT_EQ(scene.robot_state.attached_collision_objects.size(), 1u);
  const auto & payload = scene.robot_state.attached_collision_objects[0];
  EXPECT_EQ(payload.link_name, "tool0");
  EXPECT_EQ(payload.object.header.frame_id, "tool0");
  EXPECT_EQ(payload.touch_links, kPanel.touches);
  EXPECT_DOUBLE_EQ(payload.object.pose.position.z, 0.035);
  EXPECT_DOUBLE_EQ(payload.object.primitives.at(0).dimensions.at(2), 0.04);
}

TEST(Scene, NoPayload)
{
  EXPECT_TRUE(mm_bringup::scene_diff({"map", {}}, {}).robot_state.attached_collision_objects.empty());
}

TEST(Scene, ABoxThatCannotBeUsedIsNamed)
{
  expect_refused("{name: a, center: [0, 0, 0]}", "size");
  expect_refused("{name: a, center: [0, 0], size: [1, 1, 1]}", "center");
  expect_refused("{name: a, center: [0, 0, 0], size: [1, 0, 1]}", "size");
  expect_refused("{name: a, center: [.nan, 0, 0], size: [1, 1, 1]}", "center");
  expect_refused("{name: a, center: [0, 0, 0], size: [1, 1, 1], yaw: .inf}", "yaw");
  expect_refused("{center: [0, 0, 0], size: [1, 1, 1]}", "name");
  // MoveIt would keep only one of two objects of the same name.
  expect_refused("{name: good, center: [0, 0, 0], size: [1, 1, 1]}", "name");
  expect_refused("{name: floor, center: [0, 0, 0], size: [1, 1, 1]}", "name");
}

TEST(Scene, AFileThatIsMissingOrHoldsNoBoxes)
{
  EXPECT_THROW(mm_bringup::read_boxes("/nowhere/boxes.yaml"), std::runtime_error);
  EXPECT_THROW(mm_bringup::read_boxes(file("boxes: []\n")), std::runtime_error);
  EXPECT_THROW(mm_bringup::read_boxes(file("frame_id: map\n")), std::runtime_error);
  EXPECT_TRUE(mm_bringup::read_boxes(file("frame_id: map\nboxes: []\n")).boxes.empty());
}
