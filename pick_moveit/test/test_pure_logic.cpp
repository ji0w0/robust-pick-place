#include <gtest/gtest.h>

#include "pick_moveit/disturbance.hpp"
#include "pick_moveit/settle_detector.hpp"
#include "pick_moveit/tcp_geometry.hpp"

using namespace pick_moveit;
using pick_fsm::Pose;

TEST(TcpGeometry, PoseSurvivesRoundTrip) {
  const Pose in{0.4, -0.2, 0.3, 0.7};
  const Pose out = toPose(toIsometry(in));
  EXPECT_NEAR(pick_fsm::distance(in, out), 0.0, 1e-9);
  EXPECT_NEAR(out.yaw, in.yaw, 1e-9);
}

TEST(TcpGeometry, GripperPointsDown) {
  EXPECT_NEAR(tilt(toIsometry({0.4, 0.0, 0.3, 1.2})), 0.0, 1e-6);
  EXPECT_NEAR(tilt(Eigen::Isometry3d::Identity()), M_PI, 1e-6);
}

TEST(TcpGeometry, OnlyShortVerticalMovesAreStraight) {
  const Pose at{0.4, 0.0, 0.3, 0.0};
  EXPECT_TRUE(isVerticalMove(at, {0.4, 0.002, 0.2, 0.0}));
  EXPECT_FALSE(isVerticalMove(at, {0.5, 0.0, 0.2, 0.0}));
  EXPECT_FALSE(isVerticalMove(at, {0.4, 0.0, 0.2, 0.5}));
}

TEST(TcpGeometry, AngleDifferenceWraps) { EXPECT_NEAR(angleDifference(3.1, -3.1), 6.2 - 2 * M_PI, 1e-9); }

namespace {
// 60 Hz로 width(t)를 넣고, 처음 settled가 된 시각을 돌려준다. 없으면 -1.
template <typename Width>
double firstSettled(SettleDetector& detector, Width width, double duration = 3.0) {
  for (int i = 0; i <= duration * 60; ++i) {
    const double t = i / 60.0;
    detector.add(100.0 + t, width(t));
    if (detector.settled()) return t;
  }
  return -1.0;
}
}  // namespace

TEST(SettleDetector, NotSettledWhileMoving) {
  SettleDetector detector;
  const double t = firstSettled(detector, [](double t) { return std::max(0.0, 0.08 - 0.08 * t); });
  EXPECT_GT(t, 1.0);
  EXPECT_LT(t, 1.3);
}

TEST(SettleDetector, StartDelayIsNotMistakenForSettled) {
  SettleDetector detector;
  const double t = firstSettled(detector, [](double t) { return t < 0.2 ? 0.08 : std::max(0.0, 0.08 - 0.2 * (t - 0.2)); });
  EXPECT_GT(t, 0.6);
}

TEST(SettleDetector, BlockedByObjectCountsAsSettled) {
  SettleDetector detector;
  EXPECT_GT(firstSettled(detector, [](double t) { return std::max(0.05, 0.08 - 0.1 * t); }), 0.3);
}

TEST(SettleDetector, RestartForgetsOldSamples) {
  SettleDetector detector;
  ASSERT_GT(firstSettled(detector, [](double) { return 0.08; }), 0.0);
  detector.restart();
  EXPECT_FALSE(detector.settled());
}

TEST(SettleDetector, SimulationRestartDoesNotStickSettled) {
  SettleDetector detector;
  ASSERT_GT(firstSettled(detector, [](double) { return 0.08; }), 0.0);
  detector.add(0.0, 0.08);
  EXPECT_FALSE(detector.settled());
}

TEST(CubeGraspYaw, FoldsToNearestFace) {
  const auto yaw = [](double degrees) {
    const Eigen::Quaterniond q(Eigen::AngleAxisd(degrees * M_PI / 180, Eigen::Vector3d::UnitZ()));
    return pick_moveit::cubeGraspYaw(q) * 180 / M_PI;
  };
  EXPECT_NEAR(yaw(0), 0, 1e-6);
  EXPECT_NEAR(yaw(30), 30, 1e-6);
  EXPECT_NEAR(yaw(100), 10, 1e-6);
  EXPECT_NEAR(yaw(-170), 10, 1e-6);
}

TEST(CubeGraspYaw, WorksWhenCubeRolledOntoAnotherFace) {
  const Eigen::Quaterniond q(Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitZ()) *
                             Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitY()));
  EXPECT_NEAR(pick_moveit::cubeGraspYaw(q), 0.3, 1e-6);
}

TEST(Disturbance, FiresOnlyInItsOwnPhase) {
  using pick_fsm::State;
  const pick_moveit::DisturbanceTrigger trigger;
  const Pose cube{0.45, 0.0, 0.025, 0.0};
  const Pose above{0.45, 0.0, 0.145, 0.0};
  const Pose far{0.31, 0.0, 0.49, 0.0};
  const auto ready = [&](Disturbance kind, State state, const Pose& tcp, double width) {
    return trigger.ready(kind, state, tcp, cube, 0.12, width);
  };
  EXPECT_FALSE(ready(Disturbance::kPushApproach, State::kApproach, far, 0.08));
  EXPECT_TRUE(ready(Disturbance::kPushApproach, State::kApproach, above, 0.08));
  EXPECT_FALSE(ready(Disturbance::kPushDescent, State::kRecheck, above, 0.08));
  EXPECT_TRUE(ready(Disturbance::kPushDescent, State::kGrasp, above, 0.08));
  EXPECT_FALSE(ready(Disturbance::kDrop, State::kTransport, above, 0.05));
  EXPECT_TRUE(ready(Disturbance::kDrop, State::kTransport, {0.50, -0.2, 0.145, 0.0}, 0.05));
  EXPECT_FALSE(ready(Disturbance::kPlaceAway, State::kPlace, above, 0.05));
  EXPECT_TRUE(ready(Disturbance::kPlaceAway, State::kPlace, above, 0.08));
  EXPECT_FALSE(ready(Disturbance::kNone, State::kApproach, above, 0.08));
}

TEST(Disturbance, PushMovesByDistanceInDirection) {
  const Pose moved = pushed({0.45, 0.0, 0.025, 0.3}, 0.05, 90.0);
  EXPECT_NEAR(moved.x, 0.45, 1e-9);
  EXPECT_NEAR(moved.y, 0.05, 1e-9);
  EXPECT_NEAR(moved.yaw, 0.3, 1e-9);
}
