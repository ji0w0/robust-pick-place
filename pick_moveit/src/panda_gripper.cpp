#include "pick_moveit/panda_gripper.hpp"

namespace pick_moveit {

PandaGripper::PandaGripper(const rclcpp::Node::SharedPtr& node) : logger_(node->get_logger()) {
  client_ = rclcpp_action::create_client<GripperCommand>(node, "/panda_hand_controller/gripper_cmd");
  joint_sub_ = node->create_subscription<sensor_msgs::msg::JointState>(
      "joint_states", 10, [this](const sensor_msgs::msg::JointState& msg) { onJointState(msg); });
}

void PandaGripper::command(double finger_position) {
  std::uint64_t id = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    id = ++command_id_;
    accepted_ = false;  // 받아들여지기 전에는 settled()가 true가 될 수 없다.
    detector_.restart();
  }
  if (!client_->action_server_is_ready())
    RCLCPP_WARN(logger_, "집게 액션 서버가 없음. settled()는 계속 false다.");

  GripperCommand::Goal goal;
  goal.command.position = finger_position;
  rclcpp_action::Client<GripperCommand>::SendGoalOptions options;
  options.goal_response_callback = [this, id](const auto& handle) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (id != command_id_ || !handle) return;
    accepted_ = true;
    detector_.restart();
  };
  // 결과 콜백은 두지 않는다. 멈췄는지는 측정한 손가락 위치로만 판단한다.
  client_->async_send_goal(goal, options);
}

void PandaGripper::onJointState(const sensor_msgs::msg::JointState& msg) {
  double sum = 0.0;
  int found = 0;
  for (std::size_t i = 0; i < msg.name.size() && i < msg.position.size(); ++i) {
    if (msg.name[i].rfind("panda_finger_joint", 0) != 0) continue;
    sum += msg.position[i];
    ++found;
  }
  if (found != 2) return;
  std::lock_guard<std::mutex> lock(mutex_);
  width_ = sum;
  detector_.add(rclcpp::Time(msg.header.stamp).seconds(), sum);
}

bool PandaGripper::settled() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return accepted_ && detector_.settled();
}

double PandaGripper::width() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return width_;
}

}  // namespace pick_moveit
