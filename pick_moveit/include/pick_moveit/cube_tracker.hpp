#pragma once

#include <mutex>
#include <optional>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include "pick_fsm/interfaces.hpp"
#include "pick_moveit/tcp_geometry.hpp"

namespace pick_moveit {

// 큐브 위치 토픽을 IObjectTracker로 바꾼다. 시뮬레이터의 정답(/cube_pose)과 카메라로 구한 위치
// (/camera/cube_pose)의 형식이 같아서, 토픽 이름만 바꿔 같은 코드로 비교한다. 장면이 로봇 베이스를 원점에 두므로 좌표 변환은 없다.
class CubeTracker : public pick_fsm::IObjectTracker {
 public:
  CubeTracker(const rclcpp::Node::SharedPtr& node, const std::string& topic) : clock_(node->get_clock()) {
    sub_ = node->create_subscription<geometry_msgs::msg::PoseStamped>(
        topic, 10, [this](const geometry_msgs::msg::PoseStamped& msg) {
          const auto& q = msg.pose.orientation;
          std::lock_guard<std::mutex> lock(mutex_);
          stamp_ = rclcpp::Time(msg.header.stamp).seconds();
          pose_ = pick_fsm::Pose{msg.pose.position.x, msg.pose.position.y, msg.pose.position.z,
                                 cubeGraspYaw({q.w, q.x, q.y, q.z})};
        });
  }

  std::optional<pick_fsm::TimedPose> objectPose() const override {
    const double now = clock_->now().seconds();
    std::lock_guard<std::mutex> lock(mutex_);
    // 토픽이 끊겼는데 옛 위치로 내려가면 빈 곳을 집는다.
    if (!pose_ || now - stamp_ > kMaxAge) return std::nullopt;
    return pick_fsm::TimedPose{*pose_, stamp_};
  }

  static constexpr double kMaxAge = 0.5;  // [s] 시뮬레이션 시간 [추측]

 private:
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_;
  mutable std::mutex mutex_;
  double stamp_{0.0};
  std::optional<pick_fsm::Pose> pose_;
};

// use_sim_time=true이면 /clock을 따른다. 시뮬레이션이 느려져도 시간 초과가 잘못 나지 않는다.
class RosClock : public pick_fsm::IClock {
 public:
  explicit RosClock(const rclcpp::Node::SharedPtr& node) : clock_(node->get_clock()) {}
  double now() const override { return clock_->now().seconds(); }

 private:
  rclcpp::Clock::SharedPtr clock_;
};

}  // namespace pick_moveit
