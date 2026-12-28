#pragma once

#include <Eigen/Geometry>
#include <cmath>

#include "pick_fsm/types.hpp"

// 상태 머신의 Pose(x, y, z, yaw)와 MoveIt의 3차원 자세를 서로 바꾸는 순수 계산.
// ROS 없이 테스트할 수 있게 따로 두었다.
namespace pick_moveit {

// panda_hand 원점에서 손가락 끝 사이의 점까지 거리 [m].
// URDF의 손가락 관절 위치 0.0584와 손가락 길이 0.045를 더한 값이다.
constexpr double kHandToTcp = 0.1034;

// 집게가 아래를 보고, yaw만큼 돌아간 TCP 자세
inline Eigen::Isometry3d toIsometry(const pick_fsm::Pose& pose) {
  Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
  out.translation() = Eigen::Vector3d(pose.x, pose.y, pose.z);
  out.linear() = (Eigen::AngleAxisd(pose.yaw, Eigen::Vector3d::UnitZ()) *
                  Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX()))
                     .toRotationMatrix();
  return out;
}

inline pick_fsm::Pose toPose(const Eigen::Isometry3d& tcp) {
  // 집게의 x축을 바닥에 비춘 방향이 yaw다. 아래를 보는 자세에서만 의미가 있다.
  const Eigen::Vector3d x_axis = tcp.linear().col(0);
  return {tcp.translation().x(), tcp.translation().y(), tcp.translation().z(),
          std::atan2(x_axis.y(), x_axis.x())};
}

// 집게가 수직 아래에서 기울어진 각도 [rad]
inline double tilt(const Eigen::Isometry3d& tcp) {
  const double down = -tcp.linear().col(2).z();
  return std::acos(std::fmin(1.0, std::fmax(-1.0, down)));
}

inline double angleDifference(double a, double b) { return std::remainder(a - b, 2.0 * M_PI); }

// 짧은 수직 이동이면 직선으로 가야 한다. 일반 경로는 옆으로 돌아오다 물체를 칠 수 있다.
inline bool isVerticalMove(const pick_fsm::Pose& from, const pick_fsm::Pose& to) {
  return pick_fsm::horizontalDistance(from, to) < 0.01 && std::abs(to.z - from.z) < 0.25 &&
         std::abs(angleDifference(from.yaw, to.yaw)) < 0.05;
}

}  // namespace pick_moveit
