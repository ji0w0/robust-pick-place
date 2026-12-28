// 어댑터가 실제로 팔과 집게를 움직이는지 측정하는 점검 프로그램.
// "성공"이라는 응답이 아니라 측정한 관절값으로 오차를 계산하고, 시도 하나를 CSV 한 줄로 남긴다.
#include <chrono>
#include <cmath>
#include <fstream>
#include <functional>
#include <thread>

#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <rclcpp/rclcpp.hpp>

#include "pick_moveit/moveit_arm.hpp"
#include "pick_moveit/panda_gripper.hpp"
#include "pick_moveit/tcp_geometry.hpp"

using namespace std::chrono_literals;
using pick_fsm::MotionStatus;
using pick_fsm::Pose;

namespace {

// 8 cm로 연 집게와 5 cm 큐브 사이의 여유가 한쪽 1.5 cm라서 그보다 작게 잡았다.
constexpr double kMaxPositionError = 0.010;  // [m] [추측]

const char* name(MotionStatus status) {
  switch (status) {
    case MotionStatus::kRunning: return "timeout";
    case MotionStatus::kSucceeded: return "succeeded";
    case MotionStatus::kPlanFailed: return "plan_failed";
    case MotionStatus::kExecutionFailed: return "execution_failed";
  }
  return "?";
}

class Check {
 public:
  Check(const rclcpp::Node::SharedPtr& node, pick_moveit::MoveItArm& arm, pick_moveit::PandaGripper& gripper)
      : node_(node), arm_(arm), gripper_(gripper), csv_(node->get_parameter("csv").as_string()) {
    csv_ << "step,index,status,sim_seconds,position_error_mm,yaw_error_deg,tilt_deg,path_deviation_mm,width_mm,error_z_mm\n";
  }

  // 시뮬레이션 시간으로 기다린다. Play가 멈추면 시간도 멈추므로 벽시계 한도를 따로 둔다.
  bool waitUntil(const std::function<bool()>& done, double sim_limit, const std::function<void()>& each = {}) {
    const double start = now();
    const auto wall = std::chrono::steady_clock::now();
    while (rclcpp::ok() && !done()) {
      if (each) each();
      if (now() - start > sim_limit || std::chrono::steady_clock::now() - wall > 60s) return false;
      std::this_thread::sleep_for(10ms);
    }
    return rclcpp::ok();
  }

  bool ready() {
    const double start = now();
    arm_.startNamed("ready");
    waitForArm();
    const bool ok = arm_.status() == MotionStatus::kSucceeded;
    row("ready", 0, name(arm_.status()), now() - start, NAN, NAN, NAN, NAN);
    count(ok);
    return ok;
  }

  bool move(const std::string& step, int index, const Pose& target) {
    const Pose from = arm_.tcpPose();
    const double start = now();
    double deviation = 0.0;
    arm_.startMove(target);
    waitForArm([&] {
      deviation = std::max(deviation, pick_fsm::horizontalDistance(arm_.tcpPose(), from));
    });
    const double elapsed = now() - start;
    const MotionStatus status = arm_.status();
    if (status == MotionStatus::kRunning) arm_.stop();
    waitUntil([&] { return now() - start > elapsed + 0.3; }, 1.0);  // 남은 흔들림이 가라앉은 뒤 잰다.
    const auto tcp = arm_.measuredTcp();
    const Pose reached = pick_moveit::toPose(*tcp);
    const double error = pick_fsm::distance(reached, target);
    row(step, index, name(status), elapsed, error * 1e3,
        std::abs(pick_moveit::angleDifference(reached.yaw, target.yaw)) * 180 / M_PI,
        pick_moveit::tilt(*tcp) * 180 / M_PI, step == "vertical" ? deviation * 1e3 : NAN,
        (reached.z - target.z) * 1e3);
    const bool ok = status == MotionStatus::kSucceeded && error < kMaxPositionError;
    count(ok);
    return ok;
  }

  void grip(int index, bool open) {
    const double start = now();
    open ? gripper_.startOpen() : gripper_.startClose();
    const bool settled = waitUntil([&] { return gripper_.settled(); }, 5.0);
    const double error = std::abs(gripper_.width() - (open ? 0.08 : 0.0));
    row(open ? "open" : "close", index, settled ? "settled" : "timeout", now() - start, NAN, NAN, NAN, NAN);
    count(settled && error < 0.002);
  }

  // 옮기다 떨어뜨리면 상태 머신이 stop()을 부른다. 팔이 정말 서는지, 얼마나 더 가는지 잰다.
  void stopTest(int index, const Pose& target) {
    arm_.startMove(target);
    const bool moving = waitUntil([&] { return arm_.maxJointSpeed() > 0.15; }, 10.0);
    waitUntil([t = now(), this] { return now() - t > 0.3; }, 1.0);
    const Pose at = arm_.tcpPose();
    const double start = now();
    arm_.stop();
    const bool stopped = waitUntil([&] { return arm_.maxJointSpeed() < 0.02; }, 5.0);
    const double elapsed = now() - start;
    waitUntil([&] { return now() - start > elapsed + 0.5; }, 2.0);
    const Pose end = arm_.tcpPose();
    const bool short_of_target = pick_fsm::distance(end, target) > 0.02;
    row("stop", index, moving && stopped && short_of_target ? "stopped" : "not_stopped", elapsed,
        pick_fsm::distance(at, end) * 1e3, NAN, NAN, NAN);
    count(moving && stopped && short_of_target);
  }

  int passed() const { return passed_; }
  int total() const { return total_; }

 private:
  double now() const { return node_->now().seconds(); }
  void waitForArm(const std::function<void()>& each = {}) {
    waitUntil([&] { return arm_.status() != MotionStatus::kRunning; }, 30.0, each);
  }
  void count(bool ok) {
    ++total_;
    passed_ += ok;
  }
  void row(const std::string& step, int index, const std::string& status, double seconds, double error,
           double yaw, double tilt, double deviation, double error_z = NAN) {
    const double width = gripper_.width() * 1e3;
    char line[256];
    std::snprintf(line, sizeof line, "%s,%d,%s,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f", step.c_str(), index,
                  status.c_str(), seconds, error, yaw, tilt, deviation, width, error_z);
    csv_ << line << std::endl;
    RCLCPP_INFO(node_->get_logger(), "%s", line);
  }

  rclcpp::Node::SharedPtr node_;
  pick_moveit::MoveItArm& arm_;
  pick_moveit::PandaGripper& gripper_;
  std::ofstream csv_;
  int passed_{0};
  int total_{0};
};

// MoveIt은 Isaac Sim의 책상을 모른다. 알려 주지 않으면 책상을 뚫는 경로도 통과한다.
void addTable(const std::string& frame) {
  moveit_msgs::msg::CollisionObject table;
  table.header.frame_id = frame;
  table.id = "table";
  shape_msgs::msg::SolidPrimitive box;
  box.type = box.BOX;
  box.dimensions = {2.0, 2.0, 0.05};
  geometry_msgs::msg::Pose pose;
  pose.position.z = -0.035;  // 윗면을 베이스보다 1 cm 낮춰 로봇 받침과 겹치지 않게 한다.
  pose.orientation.w = 1.0;
  table.primitives.push_back(box);
  table.primitive_poses.push_back(pose);
  table.operation = table.ADD;
  moveit::planning_interface::PlanningSceneInterface().applyCollisionObject(table);
}

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("motion_check");
  node->declare_parameter("csv", "motion_check.csv");
  node->declare_parameter("planner", "ptp");
  node->declare_parameter("velocity_scale", 0.3);

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&] { executor.spin(); });

  int exit_code = 1;
  {
    pick_moveit::ArmOptions options;
    options.planner = node->get_parameter("planner").as_string();
    options.velocity_scale = node->get_parameter("velocity_scale").as_double();
    options.acceleration_scale = options.velocity_scale;
    pick_moveit::MoveItArm arm(node, options);
    pick_moveit::PandaGripper gripper(node);
    Check check(node, arm, gripper);

    const auto wall = std::chrono::steady_clock::now();
    while (rclcpp::ok() && !arm.measuredTcp() && std::chrono::steady_clock::now() - wall < 5s)
      std::this_thread::sleep_for(50ms);

    if (!arm.measuredTcp()) {
      RCLCPP_ERROR(node->get_logger(), "관절값이 오지 않음. Isaac Sim이 Play 상태인지 확인하세요.");
    } else {
      addTable("panda_link0");
      if (check.ready()) {
        // 나중에 큐브를 집고 놓을 영역. 모두 책상에서 20 cm 이상 떨어져 있다.
        const std::vector<Pose> targets = {
            {0.45, 0.00, 0.30, 0.0},  {0.55, 0.20, 0.30, 0.5},  {0.40, -0.20, 0.35, -0.5},
            {0.60, -0.10, 0.25, 0.3}, {0.35, 0.25, 0.40, 0.8},  {0.50, -0.25, 0.25, -0.8},
            {0.55, 0.05, 0.45, 0.0},  {0.40, 0.15, 0.25, -0.3}, {0.60, 0.15, 0.35, 0.6},
            {0.45, 0.00, 0.30, 0.0},
        };
        for (std::size_t i = 0; i < targets.size(); ++i) check.move("pose", static_cast<int>(i), targets[i]);
        for (int i = 0; i < 3; ++i) {
          check.move("vertical", 2 * i, {0.45, 0.0, 0.20, 0.0});
          check.move("vertical", 2 * i + 1, {0.45, 0.0, 0.30, 0.0});
        }
        for (int i = 0; i < 3; ++i) {
          check.grip(i, false);
          check.grip(i, true);
        }
        for (int i = 0; i < 3; ++i) check.stopTest(i, {0.45, i % 2 ? -0.30 : 0.30, 0.35, 0.0});
        check.ready();
      }
      RCLCPP_INFO(node->get_logger(), "통과 %d / %d (planner=%s)", check.passed(), check.total(),
                  options.planner.c_str());
      exit_code = check.total() > 1 && check.passed() == check.total() ? 0 : 1;
    }
  }
  executor.cancel();
  spinner.join();
  rclcpp::shutdown();
  return exit_code;
}
