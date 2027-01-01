#include "pick_fsm/pick_state_machine.hpp"

#include <stdexcept>
#include <utility>

namespace pick_fsm {

namespace {
constexpr double kTcpHistory = 1.0;  // [s] 물체 위치가 이보다 늦게 오지는 않는다고 본다.
}

const char* toString(State state) {
  switch (state) {
    case State::kIdle: return "idle";
    case State::kApproach: return "approach";
    case State::kRecheck: return "recheck";
    case State::kGrasp: return "grasp";
    case State::kVerifyGrasp: return "verify_grasp";
    case State::kTransport: return "transport";
    case State::kPlace: return "place";
  }
  return "unknown";
}

const char* toString(FailureReason reason) {
  switch (reason) {
    case FailureReason::kNone: return "";
    case FailureReason::kPlanFailed: return "planning_failed";
    case FailureReason::kGraspMissed: return "grasp_failed";
    case FailureReason::kDropped: return "dropped";
    case FailureReason::kTimeout: return "timeout";
  }
  return "unknown";
}

PickStateMachine::PickStateMachine(IArm& arm, IGripper& gripper, const IObjectTracker& tracker,
                                   const IClock& clock, ControllerConfig config, Params params)
    : arm_(arm),
      gripper_(gripper),
      tracker_(tracker),
      clock_(clock),
      config_(config),
      params_(params) {
  if (config_.max_retries < 0) {
    throw std::invalid_argument("max_retries must be >= 0");
  }
}

bool PickStateMachine::start(const Pose& place_target) {
  if (state_ != State::kIdle) {
    return false;
  }
  place_target_ = place_target;
  trial_start_ = clock_.now();
  retries_ = 0;
  drop_retries_ = 0;
  clear_first_ = false;
  corrections_ = 0;
  result_.reset();
  transitions_.clear();
  tcp_history_.clear();
  enter(State::kApproach);
  return true;
}

void PickStateMachine::tick() {
  if (state_ == State::kIdle) {
    return;
  }
  tcp_history_.push_back({arm_.tcpPose(), clock_.now()});
  while (tcp_history_.back().time - tcp_history_.front().time > kTcpHistory) tcp_history_.pop_front();
  // 어느 상태에서 멈추더라도 시도가 반드시 끝나도록, 시간 초과는 여기서 한 번만 검사한다.
  if (clock_.now() - trial_start_ > params_.trial_timeout) {
    fail(FailureReason::kTimeout, "trial_timeout");
    return;
  }
  switch (state_) {
    case State::kIdle: break;
    case State::kApproach: tickApproach(); break;
    case State::kRecheck: tickRecheck(); break;
    case State::kGrasp: tickGrasp(); break;
    case State::kVerifyGrasp: tickVerifyGrasp(); break;
    case State::kTransport: tickTransport(); break;
    case State::kPlace: tickPlace(); break;
  }
}

void PickStateMachine::tickApproach() {
  switch (step_) {
    case Step::kEnter:
      corrections_this_attempt_ = 0;
      blocked_ = false;
      gripper_.startOpen();
      step_ = Step::kOpening;
      break;
    case Step::kOpening:
      if (gripper_.settled()) {
        ready_at_ = clock_.now() + params_.settle_time;
        step_ = Step::kSettling;
      }
      break;
    case Step::kSettling: {
      // 재시도라면 방금 집게에서 떨어진 물체가 아직 움직일 수 있다. 멈춘 뒤에 위치를 읽는다.
      if (clock_.now() < ready_at_) {
        break;
      }
      if (clear_first_) {
        // 상자 안에서 바로 옆으로 움직이면 손가락이 상자 벽을 칠 수 있다.
        clear_first_ = false;
        moveTo(raised(place_target_, params_.approach_height), Step::kClearing);
        break;
      }
      const auto object = freshObject();
      if (object) {
        object_target_ = *object;
        moveTo(raised(object_target_, params_.approach_height), Step::kMoving);
      }
      break;
    }
    case Step::kClearing:
      if (moveFinished()) {
        ready_at_ = clock_.now();  // 더 기다릴 필요는 없지만, 팔이 비킨 뒤에 본 위치여야 한다.
        step_ = Step::kSettling;
      }
      break;
    default:
      if (moveFinished()) {
        enter(config_.recheck_enabled ? State::kRecheck : State::kGrasp);
      }
      break;
  }
}

void PickStateMachine::tickRecheck() {
  if (step_ == Step::kMoving) {
    if (moveFinished()) {
      ready_at_ = clock_.now();
      step_ = Step::kEnter;  // 고치는 동안 또 밀렸을 수 있으니 다시 확인한다.
    }
    return;
  }
  const auto object = freshObject();
  if (!object) {
    return;
  }
  const bool moved = horizontalDistance(*object, object_target_) > params_.recheck_tolerance;
  object_target_ = *object;
  if (moved && corrections_this_attempt_ < params_.max_corrections) {
    ++corrections_this_attempt_;
    ++corrections_;
    moveTo(raised(object_target_, params_.approach_height), Step::kMoving);
    return;
  }
  enter(State::kGrasp);
}

void PickStateMachine::tickGrasp() {
  switch (step_) {
    case Step::kEnter:
      moveTo(object_target_, Step::kMoving);
      break;
    case Step::kMoving:
      if (arm_.status() == MotionStatus::kExecutionFailed) {
        // 경로는 찾았는데 끝까지 못 내려간 것이다. 밀린 물체를 손가락이 누를 때 생긴다.
        // 경로 계획 실패가 아니라 못 잡은 것이므로, 놓쳤을 때처럼 들어 올리고 재시도 여부를 정한다.
        blocked_ = true;
        enter(State::kVerifyGrasp);
      } else if (moveFinished()) {
        gripper_.startClose();
        step_ = Step::kClosing;
      }
      break;
    default:
      if (gripper_.settled()) {
        enter(State::kVerifyGrasp);
      }
      break;
  }
}

void PickStateMachine::tickVerifyGrasp() {
  if (step_ == Step::kEnter) {
    // 닫힌 직후에는 쥔 것처럼 보여도 들면 미끄러질 수 있어서, 들어 올린 뒤에 판단한다.
    moveTo(raised(object_target_, params_.lift_height), Step::kMoving);
    return;
  }
  if (!moveFinished()) {
    return;
  }
  if (!blocked_ && isHeld()) {
    enter(State::kTransport);
  } else if (retries_ < config_.max_retries) {
    ++retries_;
    enter(State::kApproach);
  } else {
    fail(FailureReason::kGraspMissed, blocked_ ? "blocked_on_descent" : "not_held_after_lift");
  }
}

void PickStateMachine::tickTransport() {
  if (handleDrop()) {
    return;
  }
  if (step_ == Step::kEnter) {
    moveTo(raised(place_target_, params_.approach_height), Step::kMoving);
  } else if (moveFinished()) {
    enter(State::kPlace);
  }
}

void PickStateMachine::tickPlace() {
  switch (step_) {
    case Step::kEnter:
      if (!handleDrop()) {
        moveTo(place_target_, Step::kMoving);
      }
      break;
    case Step::kMoving:
      if (!handleDrop() && moveFinished()) {
        gripper_.startOpen();
        step_ = Step::kReleasing;
      }
      break;
    case Step::kReleasing:
      if (gripper_.settled()) {
        moveTo(raised(place_target_, params_.approach_height), Step::kRetreating);
      }
      break;
    case Step::kRetreating:
      if (moveFinished()) {
        ready_at_ = clock_.now() + params_.settle_time;
        step_ = Step::kSettling;
      }
      break;
    default: {
      if (clock_.now() < ready_at_) {
        break;
      }
      const auto object = freshObject();
      if (!object) {
        // 팔은 이미 비켰다. 계속 안 보이면 기울어졌거나 다른 곳에 있는 것이지, 시간이 모자란 것이 아니다.
        if (clock_.now() - ready_at_ > params_.place_look_time) {
          fail(FailureReason::kDropped, "not_seen_after_place");
        }
        break;
      }
      if (distance(*object, place_target_) <= params_.place_tolerance) {
        TrialResult result;
        result.success = true;
        finish(std::move(result));
      } else {
        fail(FailureReason::kDropped, "outside_place_area");
      }
      break;
    }
  }
}

void PickStateMachine::enter(State next) {
  transitions_.push_back({clock_.now() - trial_start_, state_, next});
  state_ = next;
  step_ = Step::kEnter;
  ready_at_ = clock_.now();
}

void PickStateMachine::moveTo(const Pose& target, Step next) {
  arm_.startMove(target);
  step_ = next;
}

bool PickStateMachine::moveFinished() {
  switch (arm_.status()) {
    case MotionStatus::kRunning:
      return false;
    case MotionStatus::kSucceeded:
      return true;
    case MotionStatus::kPlanFailed:
      fail(FailureReason::kPlanFailed, "no_path");
      return false;
    case MotionStatus::kExecutionFailed:
      // [추측] 기획의 원인 4가지에 실행 실패가 없어 경로 계획 실패로 묶고 detail로 구분한다.
      fail(FailureReason::kPlanFailed, "execution_failed");
      return false;
  }
  return false;
}

bool PickStateMachine::isHeld() const {
  if (gripper_.width() < params_.min_held_width) {
    return false;
  }
  // 위치 값이 잠깐 끊긴 것만으로 떨어뜨렸다고 하지 않는다. 이때는 집게 폭만 믿는다.
  // 카메라로 보면 쥐고 있는 동안 손이 물체를 가려 대부분 이 경우다.
  const auto object = tracker_.objectPose();
  // 지금의 TCP와 비교하면, 늦게 온 위치와의 사이에 팔이 움직인 만큼 떨어져 보인다.
  return !object || distance(object->pose, tcpAt(object->time)) <= params_.max_held_distance;
}

std::optional<Pose> PickStateMachine::freshObject() const {
  const auto object = tracker_.objectPose();
  if (!object || object->time < ready_at_) {
    return std::nullopt;
  }
  return object->pose;
}

Pose PickStateMachine::tcpAt(double time) const {
  for (auto it = tcp_history_.rbegin(); it != tcp_history_.rend(); ++it) {
    if (it->time <= time) return it->pose;
  }
  return tcp_history_.empty() ? arm_.tcpPose() : tcp_history_.front().pose;
}

bool PickStateMachine::handleDrop() {
  if (isHeld()) {
    return false;
  }
  if (config_.retry_after_drop && retries_ < config_.max_retries) {
    // 물체가 어디로 떨어졌는지 모르므로, 못 잡았을 때처럼 접근부터 다시 해서 위치를 새로 읽는다.
    arm_.stop();
    ++retries_;
    ++drop_retries_;
    clear_first_ = state_ == State::kPlace;
    enter(State::kApproach);
    return true;
  }
  fail(FailureReason::kDropped, "lost_while_moving");
  return true;
}

void PickStateMachine::fail(FailureReason reason, std::string detail) {
  arm_.stop();
  TrialResult result;
  result.failure = reason;
  result.failed_in = state_;
  result.detail = std::move(detail);
  finish(std::move(result));
}

void PickStateMachine::finish(TrialResult result) {
  result.retries = retries_;
  result.drop_retries = drop_retries_;
  result.corrections = corrections_;
  result.duration = clock_.now() - trial_start_;
  result_ = std::move(result);
  enter(State::kIdle);
}

}  // namespace pick_fsm
