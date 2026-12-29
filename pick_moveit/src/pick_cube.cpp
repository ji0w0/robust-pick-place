// 상태 머신을 실제 어댑터에 연결해, 고정 위치의 큐브 1개를 상자로 옮기는 일을 반복한다.
// 상태 머신의 성공 판정과 별개로 큐브의 최종 위치를 재서 CSV에 남긴다.
#include <chrono>
#include <cmath>
#include <fstream>
#include <functional>
#include <thread>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include "pick_fsm/pick_state_machine.hpp"
#include "pick_moveit/cube_tracker.hpp"
#include "pick_moveit/moveit_arm.hpp"
#include "pick_moveit/panda_gripper.hpp"
#include "pick_moveit/planning_scene.hpp"

using namespace std::chrono_literals;
using pick_fsm::MotionStatus;
using pick_fsm::Pose;

namespace {

// isaac_scene/pick_scene.py와 같은 값이어야 한다.
constexpr double kCubeHalf = 0.025;
constexpr Pose kCubeStart{0.45, 0.0, kCubeHalf, 0.0};
constexpr Pose kBoxCenter{0.50, -0.35, kCubeHalf, 0.0};
constexpr double kBoxInnerHalf = 0.075;

// 상태 머신은 상자를 모르고 목표와의 거리만 본다. 그래서 상자 안인지는 여기서 따로 확인한다.
bool insideBox(const Pose& cube) {
  const double limit = kBoxInnerHalf - kCubeHalf;
  return std::abs(cube.x - kBoxCenter.x) <= limit && std::abs(cube.y - kBoxCenter.y) <= limit &&
         std::abs(cube.z - kBoxCenter.z) < 0.005;
}

class Runner {
 public:
  Runner(const rclcpp::Node::SharedPtr& node, pick_moveit::MoveItArm& arm,
         pick_moveit::PandaGripper& gripper, pick_fsm::ControllerConfig config)
      : node_(node), arm_(arm), gripper_(gripper), tracker_(node), clock_(node), config_(config),
        controller_(node->get_parameter("controller").as_string()),
        csv_(node->get_parameter("csv").as_string()) {
    reset_pub_ = node->create_publisher<geometry_msgs::msg::PoseStamped>("set_cube_pose", 1);
    csv_ << "trial,controller,success,in_box,failure_reason,failed_in,detail,retries,corrections,"
            "sim_seconds,held_width_mm,held_offset_mm,place_error_mm,final_x,final_y,final_z\n";
  }

  // 매번 같은 관절 자세와 같은 큐브 위치에서 시작한다. 실패하면 이 회차를 시작하지 않는다.
  bool prepare() {
    gripper_.startOpen();  // 지난 회차가 쥔 채로 끝났을 수 있다.
    if (!waitUntil([&] { return gripper_.settled(); }, 10s)) return error("집게가 열리지 않음");
    arm_.startNamed("ready");
    if (!waitUntil([&] { return arm_.status() != MotionStatus::kRunning; }, 60s) ||
        arm_.status() != MotionStatus::kSucceeded)
      return error("시작 자세로 가지 못함");
    // 옮겨졌는지 측정값으로 확인할 때까지 보낸다. 토픽이라 처음 몇 개는 사라질 수 있다.
    double placed_since = -1.0;
    const bool placed = waitUntil([&] {
      const auto cube = tracker_.objectPose();
      if (!cube || pick_fsm::distance(*cube, kCubeStart) > 0.002) {
        placed_since = -1.0;
        if (++polls_ % 20 == 0) sendCube();
        return false;
      }
      if (placed_since < 0.0) placed_since = clock_.now();
      return clock_.now() - placed_since > 0.5;
    }, 20s);
    return placed || error("큐브를 시작 위치에 놓지 못함. /cube_pose가 오는지 확인하세요.");
  }

  bool trial(int index) {
    pick_fsm::PickStateMachine machine(arm_, gripper_, tracker_, clock_, config_);
    machine.start(kBoxCenter);
    std::size_t logged = 0;
    double held_width = NAN, held_offset = NAN;
    waitUntil([&] {
      machine.tick();
      for (; logged < machine.transitions().size(); ++logged) {
        const auto& t = machine.transitions()[logged];
        RCLCPP_INFO(node_->get_logger(), "[%d] %6.2f s  %s -> %s", index, t.time,
                    toString(t.from), toString(t.to));
        if (t.to != pick_fsm::State::kTransport) continue;
        held_width = gripper_.width() * 1e3;
        if (const auto cube = tracker_.objectPose())
          held_offset = pick_fsm::distance(*cube, arm_.tcpPose()) * 1e3;
      }
      return machine.result().has_value();
    }, 300s);
    if (!machine.result()) {  // /clock이 멈추면 상태 머신의 시간 초과도 오지 않는다.
      arm_.stop();
      return error("시뮬레이션 시간이 멈춤");
    }
    const pick_fsm::TrialResult& r = *machine.result();
    const auto cube = tracker_.objectPose();
    const bool in_box = r.success && cube && insideBox(*cube);
    const Pose at = cube.value_or(Pose{NAN, NAN, NAN, NAN});
    char line[320];
    std::snprintf(line, sizeof line, "%d,%s,%d,%d,%s,%s,%s,%d,%d,%.2f,%.2f,%.2f,%.2f,%.4f,%.4f,%.4f",
                  index, controller_.c_str(), r.success, in_box, toString(r.failure),
                  r.success ? "" : toString(r.failed_in), r.detail.c_str(), r.retries, r.corrections,
                  r.duration, held_width, held_offset,
                  pick_fsm::horizontalDistance(at, kBoxCenter) * 1e3, at.x, at.y, at.z);
    csv_ << line << std::endl;
    RCLCPP_INFO(node_->get_logger(), "%s", line);
    return in_box;
  }

 private:
  // 벽시계 한도. 시뮬레이션이 죽어도 프로그램이 끝나게 한다.
  bool waitUntil(const std::function<bool()>& done, std::chrono::seconds limit) {
    const auto start = std::chrono::steady_clock::now();
    while (rclcpp::ok() && !done()) {
      if (std::chrono::steady_clock::now() - start > limit) return false;
      std::this_thread::sleep_for(20ms);  // 50 Hz
    }
    return rclcpp::ok();
  }

  void sendCube() {
    geometry_msgs::msg::PoseStamped msg;
    msg.header.frame_id = "panda_link0";
    msg.header.stamp = node_->now();
    msg.pose.position.x = kCubeStart.x;
    msg.pose.position.y = kCubeStart.y;
    msg.pose.position.z = kCubeStart.z;
    msg.pose.orientation.w = 1.0;
    reset_pub_->publish(msg);
  }

  bool error(const char* text) {
    RCLCPP_ERROR(node_->get_logger(), "%s", text);
    return false;
  }

  rclcpp::Node::SharedPtr node_;
  pick_moveit::MoveItArm& arm_;
  pick_moveit::PandaGripper& gripper_;
  pick_moveit::CubeTracker tracker_;
  pick_moveit::RosClock clock_;
  pick_fsm::ControllerConfig config_;
  std::string controller_;
  std::ofstream csv_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr reset_pub_;
  int polls_{0};
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("pick_cube");
  node->declare_parameter("csv", "pick_cube.csv");
  node->declare_parameter("planner", "ptp");
  node->declare_parameter("velocity_scale", 0.3);
  node->declare_parameter("controller", "A");
  node->declare_parameter("trials", 5);

  const std::string controller = node->get_parameter("controller").as_string();
  if (controller != "A" && controller != "B" && controller != "C") {
    RCLCPP_ERROR(node->get_logger(), "controller는 A, B, C 중 하나");
    return 1;
  }
  const auto config = controller == "A"   ? pick_fsm::ControllerConfig::A()
                      : controller == "B" ? pick_fsm::ControllerConfig::B()
                                          : pick_fsm::ControllerConfig::C();
  const int trials = static_cast<int>(node->get_parameter("trials").as_int());

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&] { executor.spin(); });

  int passed = 0;
  {
    pick_moveit::ArmOptions options;
    options.planner = node->get_parameter("planner").as_string();
    options.velocity_scale = node->get_parameter("velocity_scale").as_double();
    options.acceleration_scale = options.velocity_scale;
    pick_moveit::MoveItArm arm(node, options);
    pick_moveit::PandaGripper gripper(node);
    Runner runner(node, arm, gripper, config);

    const auto wall = std::chrono::steady_clock::now();
    while (rclcpp::ok() && (!arm.measuredTcp() || !gripper.connected()) &&
           std::chrono::steady_clock::now() - wall < 10s)
      std::this_thread::sleep_for(50ms);
    if (!arm.measuredTcp() || !gripper.connected()) {
      RCLCPP_ERROR(node->get_logger(), "관절값이나 집게 서버가 없음. Isaac Sim과 MoveIt을 확인하세요.");
    } else {
      pick_moveit::addTable("panda_link0");
      for (int i = 1; i <= trials && rclcpp::ok(); ++i) {
        if (!runner.prepare()) break;
        passed += runner.trial(i);
      }
    }
    RCLCPP_INFO(node->get_logger(), "성공 %d / %d (제어기 %s)", passed, trials, controller.c_str());
  }
  executor.cancel();
  spinner.join();
  rclcpp::shutdown();
  return trials > 0 && passed == trials ? 0 : 1;
}
