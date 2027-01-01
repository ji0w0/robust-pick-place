#pragma once

#include <algorithm>
#include <deque>
#include <optional>
#include <vector>

#include "pick_fsm/interfaces.hpp"

// Isaac Sim 대신 쓰는 아주 단순한 세계. 상태 머신의 흐름만 확인하기 위한 것이다.
// 충돌, 마찰, 관절 한계가 없으므로 여기서 나온 성공률이나 시간은 실험 결과가 아니다.
namespace pick_fsm::fake {

struct Push {
  double time{0.0};
  double dx{0.0};
  double dy{0.0};
};

struct Scenario {
  std::vector<Push> pushes;       // 정해진 시각에 물체를 밀기
  int slips{0};                   // 처음 몇 번의 파지가 들어 올릴 때 미끄러질지
  std::optional<int> fail_plan;   // 몇 번째 이동(1부터)의 경로 계획이 실패할지
  std::optional<int> fail_execution;  // 몇 번째 이동의 실행이 실패할지
  std::optional<int> hang_move;   // 몇 번째 이동이 끝나지 않을지
  std::optional<double> drop_when_x_below;  // 옮기는 중 TCP의 x가 이보다 작아지면 떨어뜨리기
  std::vector<int> drop_on_moves;  // 몇 번째 이동(1부터)에서 쥔 물체를 떨어뜨릴지
  bool tracker_lost{false};       // 물체 위치를 전혀 받지 못함
  double tracker_delay{0.0};      // 물체 위치가 이만큼 늦게 도착함 [s]
  bool hidden_while_held{false};  // 쥐고 있는 동안은 손에 가려 위치가 없음
  bool hidden_after_place{false};  // 놓은 뒤로는 위치가 없음
  std::optional<Pose> roll_away_to;  // 놓은 뒤 물체가 굴러간 위치
};

class FakeWorld : public IArm, public IGripper, public IObjectTracker, public IClock {
 public:
  explicit FakeWorld(Scenario scenario = {}) : scenario_(std::move(scenario)) {}

  // IArm
  void startMove(const Pose& target) override {
    ++moves_;
    target_ = target;
    status_ = scenario_.fail_plan == moves_        ? MotionStatus::kPlanFailed
              : scenario_.fail_execution == moves_ ? MotionStatus::kExecutionFailed
                                                   : MotionStatus::kRunning;
    hanging_ = scenario_.hang_move == moves_;
  }
  MotionStatus status() const override { return status_; }
  void stop() override {
    stopped_ = true;
    target_ = tcp_;
  }
  Pose tcpPose() const override { return tcp_; }

  // IGripper
  void startOpen() override { command(kOpenWidth); }
  void startClose() override { command(0.0); }
  bool settled() const override { return time_ >= gripper_done_; }
  double width() const override { return width_; }

  // IObjectTracker
  std::optional<TimedPose> objectPose() const override {
    if (scenario_.tracker_lost) return std::nullopt;
    for (auto it = seen_.rbegin(); it != seen_.rend(); ++it)
      if (it->time <= time_ - scenario_.tracker_delay + 1e-9) return time_ - it->time < 0.5 ? std::optional(*it) : std::nullopt;
    return std::nullopt;
  }

  // IClock
  double now() const override { return time_; }

  void advance(double dt) {
    const double before = time_;
    time_ += dt;
    for (const Push& push : scenario_.pushes) {
      if (!held_ && push.time > before && push.time <= time_) {
        object_.x += push.dx;
        object_.y += push.dy;
      }
    }
    advanceGripper(before);
    advanceArm(dt);
    look();
  }

  int moves() const { return moves_; }
  bool stopped() const { return stopped_; }

  static constexpr double kOpenWidth = 0.08;
  static constexpr double kCubeSize = 0.05;
  static constexpr double kTableZ = kCubeSize / 2.0;

 private:
  void look() {
    if ((held_ && scenario_.hidden_while_held) || (placed_ && scenario_.hidden_after_place)) return;
    seen_.push_back({object_, time_});
    if (seen_.size() > 100) seen_.pop_front();
  }

  void command(double width) {
    commanded_width_ = width;
    gripper_done_ = time_ + 0.3;
  }

  void advanceGripper(double before) {
    if (before >= gripper_done_ || time_ < gripper_done_) return;
    if (commanded_width_ > 0.0) {
      width_ = commanded_width_;
      if (held_) {
        release();
        placed_ = true;
        if (scenario_.roll_away_to) object_ = *scenario_.roll_away_to;
      }
      return;
    }
    held_ = distance(object_, tcp_) < 0.02;
    width_ = held_ ? kCubeSize : 0.0;
  }

  void advanceArm(double dt) {
    if (status_ != MotionStatus::kRunning || hanging_) return;
    const double remaining = distance(tcp_, target_);
    const double ratio = remaining > 0.0 ? std::min(1.0, kSpeed * dt / remaining) : 1.0;
    tcp_.x += (target_.x - tcp_.x) * ratio;
    tcp_.y += (target_.y - tcp_.y) * ratio;
    tcp_.z += (target_.z - tcp_.z) * ratio;
    if (ratio >= 1.0) {
      tcp_ = target_;
      status_ = MotionStatus::kSucceeded;
    }
    if (!held_) return;
    object_ = tcp_;
    if (slipped_ < scenario_.slips && tcp_.z > kTableZ + 0.03) {
      ++slipped_;
      lose();
    } else if ((scenario_.drop_when_x_below && tcp_.x < *scenario_.drop_when_x_below) ||
               std::count(scenario_.drop_on_moves.begin(), scenario_.drop_on_moves.end(), moves_) > 0) {
      lose();
    }
  }

  void release() {
    held_ = false;
    object_.z = kTableZ;
  }
  void lose() {
    release();
    width_ = 0.0;
  }

  static constexpr double kSpeed = 0.25;  // m/s

  Scenario scenario_;
  double time_{0.0};
  Pose tcp_{0.3, 0.0, 0.5, 0.0};
  Pose target_{tcp_};
  Pose object_{0.5, 0.0, kTableZ, 0.0};
  std::deque<TimedPose> seen_{{object_, 0.0}};
  MotionStatus status_{MotionStatus::kSucceeded};
  double width_{0.0};
  double commanded_width_{0.0};
  double gripper_done_{0.0};
  int moves_{0};
  int slipped_{0};
  bool held_{false};
  bool placed_{false};
  bool hanging_{false};
  bool stopped_{false};
};

}  // namespace pick_fsm::fake
