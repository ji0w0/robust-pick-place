#pragma once

#include <cmath>
#include <functional>
#include <optional>
#include <string>

#include "pick_fsm/pick_state_machine.hpp"

namespace pick_moveit {

// 한 회차에 한 번 주는 방해. 로봇과 큐브의 상태만 보고 정하며, 제어기가 A, B, C 중 무엇인지는 모른다.
// 그래야 세 제어기가 같은 순간에 같은 방해를 받는다.
enum class Disturbance {
  kNone,
  kPushApproach,  // 접근 끝 무렵에 밀기. 재확인이 볼 수 있다.
  kPushDescent,   // 재확인이 끝나고 내려가기 시작할 때 밀기. 재확인은 볼 수 없다.
  kSlip,          // 처음부터 끝까지 큐브가 미끄러움
  kDrop,          // 옮기는 도중 갑자기 미끄러워짐
  kPlaceAway,     // 놓은 뒤 큐브가 상자 밖으로 나감
  kUnreachable,   // 큐브가 팔이 닿지 않는 곳에 있음
  kTrackerLost,   // 큐브 위치가 오지 않음
};

inline std::optional<Disturbance> parseDisturbance(const std::string& name) {
  if (name == "none") return Disturbance::kNone;
  if (name == "push_approach") return Disturbance::kPushApproach;
  if (name == "push_descent") return Disturbance::kPushDescent;
  if (name == "slip") return Disturbance::kSlip;
  if (name == "drop") return Disturbance::kDrop;
  if (name == "place_away") return Disturbance::kPlaceAway;
  if (name == "unreachable") return Disturbance::kUnreachable;
  if (name == "tracker_lost") return Disturbance::kTrackerLost;
  return std::nullopt;
}

// 지금이 도중에 방해를 줄 순간인지. 시각이 아니라 위치로 정한다.
// 시각으로 정하면 계획 시간이 조금만 달라져도 방해받는 위치가 달라진다.
struct DisturbanceTrigger {
  double push_before{0.15};     // 접근 목표까지 남은 거리 [m] [추측]
  double drop_after{0.12};      // 집은 곳에서 수평으로 옮긴 거리 [m] [추측]
  double released_width{0.07};  // 집게가 이만큼 열렸으면 놓은 것 [m]

  bool ready(Disturbance kind, pick_fsm::State state, const pick_fsm::Pose& tcp,
             const pick_fsm::Pose& cube_start, double approach_height, double gripper_width) const {
    using pick_fsm::State;
    switch (kind) {
      case Disturbance::kPushApproach:
        return state == State::kApproach &&
               pick_fsm::distance(tcp, pick_fsm::raised(cube_start, approach_height)) < push_before;
      case Disturbance::kPushDescent:
        return state == State::kGrasp;
      case Disturbance::kDrop:
        return state == State::kTransport && pick_fsm::horizontalDistance(tcp, cube_start) > drop_after;
      case Disturbance::kPlaceAway:
        return state == State::kPlace && gripper_width > released_width;
      default:
        return false;  // 나머지는 회차를 시작하기 전에 준다.
    }
  }
};

inline pick_fsm::Pose pushed(pick_fsm::Pose pose, double distance, double direction_deg) {
  const double direction = direction_deg * M_PI / 180.0;
  pose.x += distance * std::cos(direction);
  pose.y += distance * std::sin(direction);
  return pose;
}

}  // namespace pick_moveit
