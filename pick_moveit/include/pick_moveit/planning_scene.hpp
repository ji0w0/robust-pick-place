#pragma once

#include <string>

#include <moveit/planning_scene_interface/planning_scene_interface.hpp>

namespace pick_moveit {

// MoveIt은 Isaac Sim의 책상을 모른다. 알려 주지 않으면 책상을 뚫는 경로도 통과한다.
inline void addTable(const std::string& frame) {
  moveit_msgs::msg::CollisionObject table;
  table.header.frame_id = frame;
  table.id = "table";
  shape_msgs::msg::SolidPrimitive box;
  box.type = box.BOX;
  box.dimensions = {2.0, 2.0, 0.05};
  geometry_msgs::msg::Pose pose;
  pose.position.z = -0.035;  // 윗면을 베이스보다 1 cm 낮춰 로봇 받침과 겹치지 않게 한다.
  pose.orientation.w = 1.0;
  table.primitives.push_back(box);
  table.primitive_poses.push_back(pose);
  table.operation = table.ADD;
  moveit::planning_interface::PlanningSceneInterface().applyCollisionObject(table);
}

}  // namespace pick_moveit
