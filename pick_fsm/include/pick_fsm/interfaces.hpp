#pragma once

#include <optional>

#include "pick_fsm/types.hpp"

// 상태 머신이 바깥 세계와 만나는 유일한 지점.
// 모든 함수는 바로 반환해야 한다. 오래 걸리는 일은 시작만 하고 status()로 확인한다.
namespace pick_fsm {

enum class MotionStatus {
  kRunning,          // 계획 중이거나 움직이는 중
  kSucceeded,
  kPlanFailed,       // 경로를 찾지 못함
  kExecutionFailed,  // 경로는 찾았지만 실행이 중단됨
};

class IArm {
 public:
  virtual ~IArm() = default;
  // 손가락 끝 사이의 점(TCP)을 target으로 옮기기 시작한다.
  // 호출 직후의 status()는 반드시 새 명령의 상태여야 한다. 이전 명령의 성공이 남아 있으면 안 된다.
  virtual void startMove(const Pose& target) = 0;
  virtual MotionStatus status() const = 0;
  virtual void stop() = 0;
  virtual Pose tcpPose() const = 0;
};

class IGripper {
 public:
  virtual ~IGripper() = default;
  virtual void startOpen() = 0;
  virtual void startClose() = 0;
  // 손가락이 멈췄으면 true. 물체에 막혀 끝까지 못 닫힌 경우도 true다.
  virtual bool settled() const = 0;
  // 두 손가락 사이의 거리 [m]
  virtual double width() const = 0;
};

class IObjectTracker {
 public:
  virtual ~IObjectTracker() = default;
  // 물체 중심의 최신 위치와 그것을 본 시각. 값이 없거나 오래됐으면 nullopt.
  virtual std::optional<TimedPose> objectPose() const = 0;
};

class IClock {
 public:
  virtual ~IClock() = default;
  // 초 단위 시각. Isaac Sim에서는 벽시계가 아니라 시뮬레이션 시간이어야 한다.
  virtual double now() const = 0;
};

}  // namespace pick_fsm
