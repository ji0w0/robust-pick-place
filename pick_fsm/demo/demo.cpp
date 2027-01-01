// 가짜 세계에서 A, B, C, D의 상태 흐름을 눈으로 비교한다. 실험 결과가 아니다.
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

#include "fake_world.hpp"
#include "pick_fsm/pick_state_machine.hpp"

int main() {
  using namespace pick_fsm;

  fake::Scenario pushed;
  pushed.pushes.push_back({1.5, 0.05, 0.0});
  fake::Scenario slippery;
  slippery.slips = 1;
  fake::Scenario dropped;
  dropped.drop_on_moves = {4};  // 네 번째 이동이 옮기기다.
  const std::vector<std::pair<std::string, fake::Scenario>> scenarios{
      {"방해 없음", {}}, {"접근 중 5 cm 밀기", pushed}, {"첫 파지가 미끄러짐", slippery},
      {"옮기다 한 번 떨어뜨림", dropped}};
  const std::vector<std::pair<std::string, ControllerConfig>> controllers{
      {"A", ControllerConfig::A()}, {"B", ControllerConfig::B()},
      {"C", ControllerConfig::C()}, {"D", ControllerConfig::D()}};

  for (const auto& [scenario_name, scenario] : scenarios) {
    std::printf("== %s\n", scenario_name.c_str());
    for (const auto& [controller_name, config] : controllers) {
      fake::FakeWorld world(scenario);
      PickStateMachine machine(world, world, world, world, config);
      machine.start({0.3, 0.3, fake::FakeWorld::kTableZ, 0.0});
      while (!machine.result()) {
        machine.tick();
        world.advance(0.02);
      }
      const TrialResult& r = *machine.result();
      std::printf("%s: %s, 원인=%s, 재시도=%d, 위치 수정=%d\n  ", controller_name.c_str(),
                  r.success ? "성공" : "실패", r.success ? "없음" : toString(r.failure), r.retries, r.corrections);
      for (const Transition& t : machine.transitions()) std::printf(" -> %s", toString(t.to));
      std::printf("\n");
    }
  }
  return 0;
}
