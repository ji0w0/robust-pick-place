#pragma once

#include <cmath>

namespace pick_fsm {

// 로봇 베이스 좌표계 기준. 단위는 m, rad.
// 집게는 항상 아래를 향한다고 가정하므로 회전은 yaw만 둔다. [추측]
struct Pose {
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double yaw{0.0};
};

// 물체를 어느 시각에 어디서 봤는지. 카메라 위치는 늦게 오므로, 언제 찍은 것인지 함께 알아야 한다.
struct TimedPose {
  Pose pose;
  double time{0.0};  // IClock과 같은 시계 [s]
};

inline double distance(const Pose& a, const Pose& b) {
  return std::hypot(a.x - b.x, a.y - b.y, a.z - b.z);
}

inline double horizontalDistance(const Pose& a, const Pose& b) {
  return std::hypot(a.x - b.x, a.y - b.y);
}

inline Pose raised(Pose pose, double height) {
  pose.z += height;
  return pose;
}

}  // namespace pick_fsm
