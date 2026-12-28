#pragma once

#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit_msgs/action/execute_trajectory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "pick_fsm/interfaces.hpp"

namespace pick_moveit {

struct ArmOptions {
  // "ptp": Pilz 관절 보간. 출발과 목표가 같으면 경로도 같아 A, B, C를 공평하게 비교할 수 있다.
  // "ompl": 무작위 탐색. 장애물을 피할 수 있지만 경로가 매번 다르다.
  std::string planner{"ptp"};
  double velocity_scale{0.3};
  double acceleration_scale{0.3};
};

// IArm을 MoveIt 2로 구현한다.
// 계획과 실행은 오래 걸리므로 작업 스레드에서 하고, 바깥에는 status()로만 알린다.
class MoveItArm : public pick_fsm::IArm {
 public:
  MoveItArm(const rclcpp::Node::SharedPtr& node, ArmOptions options);
  ~MoveItArm() override;

  void startMove(const pick_fsm::Pose& target) override;
  // SRDF에 저장된 관절 자세("ready" 등)로 이동. 실험을 늘 같은 관절 자세에서 시작하기 위해 쓴다.
  void startNamed(const std::string& name);
  pick_fsm::MotionStatus status() const override { return status_; }
  void stop() override;
  pick_fsm::Pose tcpPose() const override;

  // 측정한 관절값으로 계산한 TCP 자세(로봇 베이스 기준). 아직 관절값을 못 받았으면 nullopt.
  std::optional<Eigen::Isometry3d> measuredTcp() const;
  // 측정한 관절 속도 중 가장 큰 값 [rad/s]
  double maxJointSpeed() const;

 private:
  using ExecuteTrajectory = moveit_msgs::action::ExecuteTrajectory;
  using GoalHandle = rclcpp_action::ClientGoalHandle<ExecuteTrajectory>;

  struct Command {
    std::uint64_t id{0};
    std::optional<pick_fsm::Pose> pose;
    std::string named;
  };

  void submit(Command command);
  void workerLoop();
  void run(const Command& command);
  bool plan(const Command& command, moveit_msgs::msg::RobotTrajectory& trajectory);
  bool execute(std::uint64_t id, const moveit_msgs::msg::RobotTrajectory& trajectory);
  bool isLatest(std::uint64_t id);
  bool waitForArrival(std::uint64_t id, const trajectory_msgs::msg::JointTrajectory& trajectory);
  void finish(std::uint64_t id, pick_fsm::MotionStatus status);
  void onJointState(const sensor_msgs::msg::JointState& msg);

  rclcpp::Logger logger_;
  ArmOptions options_;
  moveit::planning_interface::MoveGroupInterface group_;
  rclcpp_action::Client<ExecuteTrajectory>::SharedPtr execute_client_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;

  mutable std::mutex state_mutex_;
  moveit::core::RobotState robot_state_;
  bool has_state_{false};
  double max_joint_speed_{0.0};
  Eigen::Isometry3d tip_to_tcp_;

  std::mutex command_mutex_;
  std::condition_variable wake_;
  std::optional<Command> pending_;
  std::uint64_t latest_id_{0};
  bool shutdown_{false};
  std::atomic<pick_fsm::MotionStatus> status_{pick_fsm::MotionStatus::kSucceeded};
  std::thread worker_;
};

}  // namespace pick_moveit
