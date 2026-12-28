#pragma once

#include <algorithm>
#include <deque>

namespace pick_moveit {

// 손가락이 멈췄는지를 측정한 폭으로 판단한다.
// 집게 액션의 결과를 쓰지 않는 이유: Isaac 예제의 gripper_to_isaac은 실제 위치를 보지 않고
// 정해진 시간 뒤에 답한다. 물체에 막힌 경우와 빈 손으로 닫힌 경우도 구분하지 못한다.
class SettleDetector {
 public:
  // 새 명령. 첫 측정값의 시각을 명령 시각으로 삼아 시계를 하나만 쓴다.
  void restart() {
    samples_.clear();
    started_ = false;
  }

  void add(double time, double width) {
    if (!samples_.empty() && time < samples_.back().time) restart();  // 시뮬레이션 다시 시작
    if (!started_) {
      started_ = true;
      start_ = time;
    }
    samples_.push_back({time, width});
    // 구간 시작 직전 측정값 하나는 남겨야 구간이 다 찼는지 알 수 있다.
    while (samples_.size() > 1 && samples_[1].time <= time - kWindow) samples_.pop_front();
  }

  bool settled() const {
    if (!started_) return false;
    const double now = samples_.back().time;
    // 명령 직후에는 아직 움직이기 전이라 멈춘 것처럼 보인다.
    if (now - start_ < kMinTime || now - samples_.front().time < kWindow) return false;
    const auto [low, high] = std::minmax_element(
        samples_.begin(), samples_.end(),
        [](const Sample& a, const Sample& b) { return a.width < b.width; });
    return high->width - low->width < kTolerance;
  }

  static constexpr double kMinTime = 0.4;      // [s] [추측]
  static constexpr double kWindow = 0.2;       // [s] [추측]
  static constexpr double kTolerance = 0.0005;  // [m] [추측]

 private:
  struct Sample {
    double time;
    double width;
  };
  std::deque<Sample> samples_;
  double start_{0.0};
  bool started_{false};
};

}  // namespace pick_moveit
