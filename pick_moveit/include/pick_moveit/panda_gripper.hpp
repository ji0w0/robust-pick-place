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
  // 액션 서버와 연결됐는지. 연결되기 전에 보낸 명령은 사라지므로 시작할 때 한 번 확인한다.
  bool connected() const { return client_->action_server_is_ready(); }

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
