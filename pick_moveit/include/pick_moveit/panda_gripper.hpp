#pragma once

#include <mutex>

#include <control_msgs/action/gripper_command.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "pick_fsm/interfaces.hpp"
#include "pick_moveit/settle_detector.hpp"

namespace pick_moveit {

// IGripper를 집게 액션으로 구현한다.
// MoveIt의 hand 그룹을 거치지 않는다. 손가락 하나를 여닫는 데 경로 계획은 필요 없고,
// 물체에 막혀 멈춘 것을 MoveIt이 실행 실패로 처리할 수 있기 때문이다.
class PandaGripper : public pick_fsm::IGripper {
 public:
  explicit PandaGripper(const rclcpp::Node::SharedPtr& node);

  void startOpen() override { command(0.04); }
  void startClose() override { command(0.0); }
  bool settled() const override;
  double width() const override;

 private:
  using GripperCommand = control_msgs::action::GripperCommand;

  void command(double finger_position);
  void onJointState(const sensor_msgs::msg::JointState& msg);

  rclcpp::Logger logger_;
  rclcpp_action::Client<GripperCommand>::SharedPtr client_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;

  mutable std::mutex mutex_;
  SettleDetector detector_;
  bool accepted_{true};
  std::uint64_t command_id_{0};
  double width_{0.0};
};

}  // namespace pick_moveit
