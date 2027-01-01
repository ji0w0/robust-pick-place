// 외부 라이브러리 없이 빌드되도록 작은 검사 매크로만 쓴다.
// ROS 2 패키지로 옮길 때 ament_cmake_gtest로 바꾸면 된다.
#include <cstdio>
#include <functional>
#include <string>
#include <utility>
#include <vector>

#include "fake_world.hpp"
#include "pick_fsm/pick_state_machine.hpp"

using namespace pick_fsm;
using fake::FakeWorld;
using fake::Scenario;

namespace {

int g_failures = 0;

#define CHECK(condition)                                                   \
  do {                                                                     \
    if (!(condition)) {                                                    \
      ++g_failures;                                                        \
      std::printf("    %s:%d 실패: %s\n", __FILE__, __LINE__, #condition); \
    }                                                                      \
  } while (false)

const Pose kPlace{0.3, 0.3, FakeWorld::kTableZ, 0.0};
constexpr double kDt = 0.02;
// 접근은 약 0.8초에 위치를 읽고 약 2.4초에 도착한다. 그 사이에 민다.
constexpr double kDuringApproach = 1.5;

struct Run {
  TrialResult result;
  std::vector<State> path;  // 거쳐 간 상태
  int moves{0};
  bool stopped{false};
};

Run run(ControllerConfig config, Scenario scenario) {
  FakeWorld world(std::move(scenario));
  PickStateMachine machine(world, world, world, world, config);
  Run out;
  CHECK(machine.start(kPlace));
  for (int i = 0; i < 10000 && !machine.result(); ++i) {
    machine.tick();
    world.advance(kDt);
  }
  CHECK(machine.result().has_value());
  CHECK(machine.state() == State::kIdle);
  if (machine.result()) out.result = *machine.result();
  for (const Transition& t : machine.transitions()) out.path.push_back(t.to);
  out.moves = world.moves();
  out.stopped = world.stopped();
  return out;
}

bool failedWith(const Run& r, FailureReason reason, State in) {
  return !r.result.success && r.result.failure == reason && r.result.failed_in == in;
}

const std::vector<State> kPathWithRecheck{State::kApproach,    State::kRecheck,   State::kGrasp,
                                          State::kVerifyGrasp, State::kTransport, State::kPlace,
                                          State::kIdle};
const std::vector<State> kPathWithoutRecheck{State::kApproach,  State::kGrasp, State::kVerifyGrasp,
                                             State::kTransport, State::kPlace, State::kIdle};

Scenario pushed() {
  Scenario s;
  s.pushes.push_back({kDuringApproach, 0.05, 0.0});
  return s;
}

// ---- 제어기 A, B, C, D ----

void allControllersSucceedWithoutDisturbance() {
  const Run a = run(ControllerConfig::A(), {});
  const Run b = run(ControllerConfig::B(), {});
  const Run c = run(ControllerConfig::C(), {});
  const Run d = run(ControllerConfig::D(), {});
  CHECK(a.result.success && b.result.success && c.result.success && d.result.success);
  CHECK(a.path == kPathWithoutRecheck);
  CHECK(b.path == kPathWithRecheck);
  CHECK(c.path == kPathWithRecheck);
  CHECK(d.path == kPathWithRecheck && d.moves == c.moves);
  CHECK(a.result.failure == FailureReason::kNone);
  CHECK(b.result.corrections == 0 && c.result.retries == 0);
}

void controllerAMissesPushedObject() {
  const Run r = run(ControllerConfig::A(), pushed());
  CHECK(failedWith(r, FailureReason::kGraspMissed, State::kVerifyGrasp));
  CHECK(r.result.retries == 0);
}

void controllerBCorrectsPushedObject() {
  const Run r = run(ControllerConfig::B(), pushed());
  CHECK(r.result.success);
  CHECK(r.result.corrections == 1);
}

void controllerBDoesNotRetrySlip() {
  Scenario s;
  s.slips = 1;
  const Run r = run(ControllerConfig::B(), s);
  CHECK(failedWith(r, FailureReason::kGraspMissed, State::kVerifyGrasp));
  CHECK(r.result.retries == 0);
}

void controllerCRetriesUntilHeld() {
  Scenario s;
  s.slips = 2;
  const Run r = run(ControllerConfig::C(), s);
  CHECK(r.result.success);
  CHECK(r.result.retries == 2);
  // 파지 확인에 실패하면 접근으로 돌아간다.
  CHECK(r.path.size() > 4 && r.path[3] == State::kVerifyGrasp && r.path[4] == State::kApproach);
}

// 이동 순서: 1 접근, 2 내려가기, 3 들기, 4 옮기기, 5 놓으러 내려가기, 6 물러나기
void controllerDRetriesAfterDropInTransport() {
  Scenario s;
  s.drop_on_moves = {4};
  const Run c = run(ControllerConfig::C(), s);
  CHECK(failedWith(c, FailureReason::kDropped, State::kTransport));
  CHECK(c.result.retries == 0);
  const Run d = run(ControllerConfig::D(), s);
  CHECK(d.result.success);
  CHECK(d.result.retries == 1 && d.result.drop_retries == 1);
  CHECK(d.stopped);  // 빈손으로 계속 가지 않고 멈춘다.
  CHECK(d.path.size() > 6 && d.path[4] == State::kTransport && d.path[5] == State::kApproach);
  CHECK(d.moves == 4 + 6);
}

void controllerDClearsBoxBeforeRetry() {
  Scenario s;
  s.drop_on_moves = {5};
  const Run d = run(ControllerConfig::D(), s);
  CHECK(d.result.success);
  CHECK(d.result.drop_retries == 1);
  CHECK(d.moves == 5 + 1 + 6);  // 상자 위로 올라가는 이동이 하나 더 있다.
}

void controllerDSharesRetryLimit() {
  Scenario dropping;
  dropping.drop_on_moves = {4, 8, 12};  // 시도마다 네 번째 이동이 옮기기다.
  const Run d = run(ControllerConfig::D(), dropping);
  CHECK(failedWith(d, FailureReason::kDropped, State::kTransport));
  CHECK(d.result.retries == 2 && d.result.drop_retries == 2);
  // 못 잡아서 쓴 재시도와 떨어뜨려서 쓴 재시도를 합쳐 2회다.
  dropping.slips = 1;  // 첫 시도는 들기에서 끝나 옮기기가 7, 11번째가 된다.
  dropping.drop_on_moves = {7, 11};
  const Run mixed = run(ControllerConfig::D(), dropping);
  CHECK(failedWith(mixed, FailureReason::kDropped, State::kTransport));
  CHECK(mixed.result.retries == 2 && mixed.result.drop_retries == 1);
}

// ---- 실패 원인 4가지 ----

void failureNamesMatchCsv() {
  CHECK(std::string(toString(FailureReason::kNone)).empty());
  CHECK(std::string(toString(FailureReason::kPlanFailed)) == "planning_failed");
  CHECK(std::string(toString(FailureReason::kGraspMissed)) == "grasp_failed");
  CHECK(std::string(toString(FailureReason::kDropped)) == "dropped");
  CHECK(std::string(toString(FailureReason::kTimeout)) == "timeout");
}

void planFailure() {
  Scenario s;
  s.fail_plan = 1;
  // 경로 계획 실패는 재시도 대상이 아니다.
  const Run r = run(ControllerConfig::C(), s);
  CHECK(failedWith(r, FailureReason::kPlanFailed, State::kApproach));
  CHECK(r.result.detail == "no_path");
  CHECK(r.moves == 1);
}

void graspMissedAfterAllRetries() {
  Scenario s;
  s.slips = 3;
  const Run r = run(ControllerConfig::C(), s);
  CHECK(failedWith(r, FailureReason::kGraspMissed, State::kVerifyGrasp));
  CHECK(r.result.retries == 2);
}

void droppedDuringTransport() {
  Scenario s;
  s.drop_when_x_below = 0.4;
  const Run r = run(ControllerConfig::C(), s);
  CHECK(failedWith(r, FailureReason::kDropped, State::kTransport));
  CHECK(r.result.retries == 0);
  CHECK(r.stopped);
}

void timeoutWhenMotionHangs() {
  Scenario s;
  s.hang_move = 2;
  const Run r = run(ControllerConfig::C(), s);
  CHECK(failedWith(r, FailureReason::kTimeout, State::kGrasp));
  CHECK(r.result.duration > 60.0 && r.result.duration < 60.1);
  CHECK(r.stopped);
}

// ---- 경계 상황 ----

void executionFailureIsRecordedSeparately() {
  Scenario s;
  s.fail_execution = 1;
  const Run r = run(ControllerConfig::A(), s);
  CHECK(failedWith(r, FailureReason::kPlanFailed, State::kApproach));
  CHECK(r.result.detail == "execution_failed");
}

void droppedWhenObjectEndsOutsidePlaceArea() {
  Scenario s;
  s.roll_away_to = Pose{0.6, 0.3, FakeWorld::kTableZ, 0.0};
  const Run r = run(ControllerConfig::A(), s);
  CHECK(failedWith(r, FailureReason::kDropped, State::kPlace));
  CHECK(r.result.detail == "outside_place_area");
}

void timeoutWhenObjectIsNeverSeen() {
  Scenario s;
  s.tracker_lost = true;
  const Run r = run(ControllerConfig::B(), s);
  CHECK(failedWith(r, FailureReason::kTimeout, State::kApproach));
  CHECK(r.moves == 0);
}

void correctionsAreBounded() {
  Scenario s;
  for (int i = 0; i < 200; ++i) s.pushes.push_back({kDuringApproach + 0.1 * i, 0.0, 0.01});
  const Run r = run(ControllerConfig::B(), s);
  CHECK(r.result.corrections == 3);
}

// 이동 순서: 1 접근, 2 내려가기. 재확인에서 위치를 고치지 않으면 B, C도 같다.
void blockedDescentIsMissedGrasp() {
  Scenario s;
  s.fail_execution = 2;
  const Run b = run(ControllerConfig::B(), s);
  CHECK(failedWith(b, FailureReason::kGraspMissed, State::kVerifyGrasp));
  CHECK(b.result.detail == "blocked_on_descent");
  CHECK(b.moves == 3);  // 누른 채로 끝내지 않고 들어 올린다.
}

void controllerCRetriesAfterBlockedDescent() {
  Scenario s;
  s.fail_execution = 2;
  const Run c = run(ControllerConfig::C(), s);
  CHECK(c.result.success);
  CHECK(c.result.retries == 1);
}

// ---- 카메라처럼 늦게 오거나 가려지는 위치 ----

// 0.3초 늦으면 팔은 그사이 7.5 cm를 움직인다. 지금 TCP와 비교하면 쥐고 있어도 놓친 것으로 보인다.
void lateObjectPoseIsNotADrop() {
  Scenario s;
  s.tracker_delay = 0.3;
  for (const auto& config : {ControllerConfig::A(), ControllerConfig::D()}) {
    const Run r = run(config, s);
    CHECK(r.result.success);
    CHECK(r.result.retries == 0);
  }
}

// 재확인 직전에 밀리면, 늦게 온 위치에는 밀리기 전의 모습이 담겨 있다.
void recheckIgnoresPoseSeenBeforeArrival() {
  Scenario s;
  s.tracker_delay = 0.3;
  const Run plain = run(ControllerConfig::B(), s);
  CHECK(plain.result.success);
  for (double before = 0.02; before < 0.3; before += 0.04) {
    Scenario late = s;
    FakeWorld world(s);
    PickStateMachine machine(world, world, world, world, ControllerConfig::B());
    machine.start(kPlace);
    while (machine.state() != State::kRecheck) {
      machine.tick();
      world.advance(kDt);
    }
    late.pushes.push_back({machine.transitions().back().time - before, 0.05, 0.0});
    const Run r = run(ControllerConfig::B(), late);
    CHECK(r.result.success);
    CHECK(r.result.corrections == 1);
  }
}

void hiddenWhileHeldUsesGripperWidth() {
  Scenario s;
  s.hidden_while_held = true;
  const Run ok = run(ControllerConfig::D(), s);
  CHECK(ok.result.success && ok.result.retries == 0);
  s.drop_on_moves = {4};
  const Run dropped = run(ControllerConfig::D(), s);
  CHECK(dropped.result.success && dropped.result.drop_retries == 1);
}

void unseenAfterPlaceIsDropped() {
  Scenario s;
  s.hidden_after_place = true;
  const Run r = run(ControllerConfig::C(), s);
  CHECK(failedWith(r, FailureReason::kDropped, State::kPlace));
  CHECK(r.result.detail == "not_seen_after_place");
}

void machineCanBeReused() {
  FakeWorld world;
  PickStateMachine machine(world, world, world, world, ControllerConfig::A());
  const auto finish = [&] {
    while (!machine.result()) {
      machine.tick();
      world.advance(kDt);
    }
  };
  CHECK(machine.start(kPlace));
  CHECK(!machine.start(kPlace));  // 실행 중에는 다시 시작할 수 없다.
  finish();
  CHECK(machine.result()->success);
  CHECK(machine.start({0.5, 0.0, FakeWorld::kTableZ, 0.0}));
  CHECK(!machine.result());
  finish();
  CHECK(machine.result()->success);
}

}  // namespace

int main() {
  const std::vector<std::pair<std::string, std::function<void()>>> tests{
      {"A, B, C, D: 방해가 없으면 모두 성공", allControllersSucceedWithoutDisturbance},
      {"A: 밀린 물체를 못 잡음", controllerAMissesPushedObject},
      {"B: 재확인으로 밀린 물체를 잡음", controllerBCorrectsPushedObject},
      {"B: 미끄러지면 재시도하지 않음", controllerBDoesNotRetrySlip},
      {"C: 두 번 미끄러져도 재시도로 성공", controllerCRetriesUntilHeld},
      {"D: 옮기다 떨어뜨려도 재시도로 성공", controllerDRetriesAfterDropInTransport},
      {"D: 상자에서 떨어뜨리면 올라간 뒤 재시도", controllerDClearsBoxBeforeRetry},
      {"D: 재시도는 모두 합쳐 2회까지", controllerDSharesRetryLimit},
      {"원인 1: 경로 계획 실패", planFailure},
      {"원인 2: 못 잡음 (재시도 2회 소진)", graspMissedAfterAllRetries},
      {"원인 3: 떨어뜨림", droppedDuringTransport},
      {"원인 4: 시간 초과", timeoutWhenMotionHangs},
      {"실패 원인 이름이 결과 CSV와 같음", failureNamesMatchCsv},
      {"실행 실패는 detail로 구분", executionFailureIsRecordedSeparately},
      {"내려가다 막히면 못 잡음", blockedDescentIsMissedGrasp},
      {"C: 내려가다 막혀도 재시도로 성공", controllerCRetriesAfterBlockedDescent},
      {"놓은 뒤 목표 밖이면 떨어뜨림", droppedWhenObjectEndsOutsidePlaceArea},
      {"물체 위치를 못 받으면 시간 초과", timeoutWhenObjectIsNeverSeen},
      {"계속 밀려도 수정은 3회까지", correctionsAreBounded},
      {"위치가 늦게 와도 떨어뜨린 것으로 보지 않음", lateObjectPoseIsNotADrop},
      {"재확인은 도착한 뒤에 본 위치만 씀", recheckIgnoresPoseSeenBeforeArrival},
      {"쥐고 있는 동안 가려지면 집게 폭으로 판단", hiddenWhileHeldUsesGripperWidth},
      {"놓은 뒤 계속 안 보이면 떨어뜨림", unseenAfterPlaceIsDropped},
      {"끝난 뒤 다시 시작 가능", machineCanBeReused},
  };
  int failed_tests = 0;
  for (const auto& [name, test] : tests) {
    const int before = g_failures;
    test();
    const bool ok = g_failures == before;
    if (!ok) ++failed_tests;
    std::printf("[%s] %s\n", ok ? "통과" : "실패", name.c_str());
  }
  std::printf("%zu개 중 %zu개 통과\n", tests.size(), tests.size() - failed_tests);
  return failed_tests == 0 ? 0 : 1;
}
