#pragma once

#include <deque>
#include <optional>
#include <string>
#include <vector>

#include "pick_fsm/interfaces.hpp"
#include "pick_fsm/types.hpp"

namespace pick_fsm {

enum class State {
  kIdle,         // 대기
  kApproach,     // 접근
  kRecheck,      // 위치 재확인
  kGrasp,        // 집기
  kVerifyGrasp,  // 파지 확인
  kTransport,    // 옮기기
  kPlace,        // 놓기
};

// toString() 값은 실험 결과 CSV의 failure_reason과 같다. 성공(kNone)이면 빈 문자열이다.
enum class FailureReason {
  kNone,
  kPlanFailed,   // 경로 계획 실패
  kGraspMissed,  // 못 잡음
  kDropped,      // 떨어뜨림
  kTimeout,      // 시간 초과
};

const char* toString(State state);
const char* toString(FailureReason reason);

// A, B, C, D의 차이는 이 세 값뿐이다. 나머지 동작은 모두 같아야 비교가 공정하다.
struct ControllerConfig {
  bool recheck_enabled{false};
  int max_retries{0};            // 못 잡았을 때와 떨어뜨렸을 때를 합친 횟수
  bool retry_after_drop{false};  // 옮기다 떨어뜨린 뒤에도 다시 집을지

  static ControllerConfig A() { return {false, 0, false}; }
  static ControllerConfig B() { return {true, 0, false}; }
  static ControllerConfig C() { return {true, 2, false}; }
  // 재시도 한도는 C와 같다. 한도까지 늘리면 좋아져도 어느 쪽 덕분인지 알 수 없다.
  static ControllerConfig D() { return {true, 2, true}; }
};

// 모두 [추측]이다. 5 cm 정도의 큐브를 가정했고, Isaac Sim에서 예비 실험으로 맞춰야 한다.
struct Params {
  double approach_height{0.12};    // 물체 위 몇 m에서 내려가기 시작할지
  double lift_height{0.10};        // 파지 확인을 위해 들어 올리는 높이
  double recheck_tolerance{0.005};  // 이보다 많이 밀렸으면 접근 위치를 고친다
  int max_corrections{3};          // 한 번의 시도에서 접근 위치를 고치는 최대 횟수
  double min_held_width{0.02};     // 집게가 이보다 좁게 닫혔으면 빈손이다
  double max_held_distance{0.04};  // 물체가 TCP에서 이보다 멀면 쥐고 있지 않다
  double place_tolerance{0.05};    // 놓은 물체가 목표에서 이 안에 있어야 성공이다
  double settle_time{0.5};         // 집게를 연 뒤 물체가 멈추기를 기다리는 시간
  double place_look_time{3.0};     // 놓은 물체가 이 시간 동안 안 보이면 떨어뜨린 것으로 본다
  double trial_timeout{60.0};      // 재시도를 포함한 1회 전체의 제한 시간
};

struct Transition {
  double time{0.0};  // start() 이후 경과 시간 [s]
  State from{State::kIdle};
  State to{State::kIdle};
};

struct TrialResult {
  bool success{false};
  FailureReason failure{FailureReason::kNone};
  State failed_in{State::kIdle};  // 실패했을 때의 상태. 성공이면 의미 없다.
  std::string detail;             // 실패 원인을 더 자세히 나눈 값
  int retries{0};
  int drop_retries{0};  // retries 중 떨어뜨린 뒤에 다시 시도한 횟수
  int corrections{0};  // 재확인으로 접근 위치를 고친 횟수. 모든 시도의 합.
  double duration{0.0};
};

class PickStateMachine {
 public:
  PickStateMachine(IArm& arm, IGripper& gripper, const IObjectTracker& tracker,
                   const IClock& clock, ControllerConfig config, Params params = {});

  // 대기 상태에서만 시작된다. 이미 실행 중이면 false.
  // place_target은 물체 중심이 놓일 위치다.
  bool start(const Pose& place_target);

  // 일정한 주기로 호출한다(예: 50 Hz). 기다리지 않고 바로 반환한다.
  void tick();

  State state() const { return state_; }
  // 한 번의 시도가 끝나면 값이 생기고, 다음 start()에서 지워진다.
  const std::optional<TrialResult>& result() const { return result_; }
  const std::vector<Transition>& transitions() const { return transitions_; }
  // 집으러 내려가는 위치. 정답과 비교해 기록할 때 쓴다.
  const Pose& objectTarget() const { return object_target_; }

 private:
  // 한 상태 안의 세부 단계
  enum class Step { kEnter, kOpening, kSettling, kMoving, kClosing, kReleasing, kRetreating, kClearing };

  void tickApproach();
  void tickRecheck();
  void tickGrasp();
  void tickVerifyGrasp();
  void tickTransport();
  void tickPlace();

  void enter(State next);
  void moveTo(const Pose& target, Step next);
  // 이동이 끝났으면 true. 이동이 실패했으면 시도를 실패로 끝내고 false.
  bool moveFinished();
  bool isHeld() const;
  // ready_at_ 뒤에 본 위치만 돌려준다.
  std::optional<Pose> freshObject() const;
  Pose tcpAt(double time) const;
  // 쥐고 있지 않으면 true. 이때 다시 집으러 가거나(D) 시도를 "떨어뜨림"으로 끝낸다.
  bool handleDrop();
  void fail(FailureReason reason, std::string detail);
  void finish(TrialResult result);

  IArm& arm_;
  IGripper& gripper_;
  const IObjectTracker& tracker_;
  const IClock& clock_;
  const ControllerConfig config_;
  const Params params_;

  State state_{State::kIdle};
  Step step_{Step::kEnter};
  double trial_start_{0.0};
  double ready_at_{0.0};  // 이 시각보다 먼저 본 위치로는 판단하지 않는다.
  std::deque<TimedPose> tcp_history_;  // 최근 1초의 TCP 위치
  Pose place_target_;
  Pose object_target_;  // 마지막으로 확인한 물체 위치. 제어기 A는 접근할 때 한 번만 정한다.
  bool blocked_{false};  // 이번 시도에서 내려가다 막혔는지
  bool clear_first_{false};  // 다시 접근하기 전에 상자 위로 먼저 올라가야 하는지
  int retries_{0};
  int drop_retries_{0};
  int corrections_{0};
  int corrections_this_attempt_{0};
  std::optional<TrialResult> result_;
  std::vector<Transition> transitions_;
};

}  // namespace pick_fsm
