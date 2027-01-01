// 상태 머신을 실제 어댑터에 연결해, 정한 위치의 큐브 1개를 상자로 옮기는 일을 반복한다.
// disturbance를 정하면 회차마다 한 번 방해를 준다.
// pose_source가 camera면 상태 머신은 카메라로 구한 위치만 본다. 준비, 방해, 측정은 늘 시뮬레이터의 정답을 쓴다.
// 상태 머신의 판정과 별개로 큐브의 최대 높이와 최종 위치를 재서 CSV에 남긴다.
#include <chrono>
#include <cmath>
#include <fstream>
#include <functional>
#include <optional>
#include <thread>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include "pick_fsm/pick_state_machine.hpp"
#include "pick_moveit/cube_tracker.hpp"
#include "pick_moveit/disturbance.hpp"
#include "pick_moveit/moveit_arm.hpp"
#include "pick_moveit/panda_gripper.hpp"
#include "pick_moveit/planning_scene.hpp"

using namespace std::chrono_literals;
using pick_fsm::MotionStatus;
using pick_fsm::Pose;
using pick_moveit::Disturbance;

namespace {

// isaac_scene/pick_scene.py와 같은 값이어야 한다.
constexpr double kCubeHalf = 0.025;
constexpr Pose kBoxCenter{0.50, -0.35, kCubeHalf, 0.0};
constexpr double kBoxInnerHalf = 0.075;
constexpr double kFriction = 0.8;
constexpr Pose kUnreachableStart{0.85, 0.30, kCubeHalf, 0.0};  // 테이블 위지만 팔이 닿지 않는다.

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
      : node_(node), arm_(arm), gripper_(gripper), truth_(node, "cube_pose"), clock_(node), config_(config),
        pose_source_(node->get_parameter("pose_source").as_string()),
        controller_(node->get_parameter("controller").as_string()),
        csv_(node->get_parameter("csv").as_string()),
        disturbance_name_(node->get_parameter("disturbance").as_string()),
        disturbance_(*pick_moveit::parseDisturbance(disturbance_name_)),
        cube_start_(disturbance_ == Disturbance::kUnreachable
                        ? kUnreachableStart
                        : Pose{node->get_parameter("cube_x").as_double(),
                               node->get_parameter("cube_y").as_double(), kCubeHalf,
                               node->get_parameter("cube_yaw").as_double()}) {
    scene_ = std::make_shared<rclcpp::AsyncParametersClient>(node, "pick_scene");
    if (pose_source_ == "camera") camera_.emplace(node, "camera/cube_pose");
    reset_pub_ = node->create_publisher<geometry_msgs::msg::PoseStamped>("set_cube_pose", 1);
    csv_ << "trial,controller,success,in_box,failure_reason,failed_in,detail,retries,corrections,"
            "sim_seconds,held_width_mm,held_offset_mm,place_error_mm,final_x,final_y,final_z,"
            "disturbance,push_deg,disturbed_at,max_cube_z,time_limit_s,drop_retries,pose_source,aim_error_mm,ended_in_box\n";
  }

  // 매번 같은 관절 자세와 같은 큐브 위치에서 시작한다. 실패하면 이 회차를 시작하지 않는다.
  bool prepare() {
    // 지난 회차의 방해를 먼저 되돌린다.
    if (!setScene("publish_cube_pose", true) || !setScene("cube_friction", kFriction)) return false;
    // 지난 회차가 큐브를 쥐거나 누른 채로 끝났을 수 있다. 누르고 있으면 손가락이 떨려 멈춘 것으로
    // 보이지 않으므로, 잠깐만 기다리고 팔을 뺀 뒤에 열렸는지 확인한다.
    gripper_.startOpen();
    waitUntil([&] { return gripper_.settled(); }, 3s);
    arm_.startNamed("ready");
    if (!waitUntil([&] { return arm_.status() != MotionStatus::kRunning; }, 60s) ||
        arm_.status() != MotionStatus::kSucceeded)
      return error("시작 자세로 가지 못함");
    if (!waitUntil([&] { return gripper_.settled(); }, 10s)) return error("집게가 열리지 않음");
    // 옮겨졌는지 측정값으로 확인할 때까지 보낸다. 토픽이라 처음 몇 개는 사라질 수 있다.
    double placed_since = -1.0;
    const bool placed = waitUntil([&] {
      const auto cube = truePose();
      // 큐브는 90도마다 같은 모양이라 그 나머지만 비교한다.
      if (!cube || pick_fsm::distance(*cube, cube_start_) > 0.002 ||
          std::abs(std::remainder(cube->yaw - cube_start_.yaw, M_PI / 2)) > 0.01) {
        placed_since = -1.0;
        if (++polls_ % 20 == 0) sendCube(cube_start_);
        return false;
      }
      if (placed_since < 0.0) placed_since = clock_.now();
      return clock_.now() - placed_since > 0.5;
    }, 20s);
    if (!placed) return error("큐브를 시작 위치에 놓지 못함. /cube_pose가 오는지 확인하세요.");
    // 프로그램을 새로 켜면 위치 토픽이 이어지는 데 시간이 걸린다. 그 시간이 작업 시간에 섞이지 않게 기다린다.
    // 끝내 안 보여도 시작한다. 카메라가 못 찾은 것도 결과이므로 무효로 숨기지 않는다.
    if (camera_ && !waitUntil([&] { return camera_->objectPose().has_value(); }, 10s)) {
      if (node_->count_publishers("camera/cube_pose") == 0) return error("cube_detector가 없음");
      RCLCPP_WARN(node_->get_logger(), "카메라에 큐브가 보이지 않는 채로 시작");
    }
    if (disturbance_ == Disturbance::kSlip) return setScene("cube_friction", slip_friction_);
    if (disturbance_ == Disturbance::kTrackerLost) return setScene("publish_cube_pose", false);
    return true;
  }

  bool trial(int index) {
    pick_fsm::PickStateMachine machine(arm_, gripper_, camera_ ? *camera_ : truth_, clock_, config_);
    machine.start(kBoxCenter);
    std::size_t logged = 0;
    double held_width = NAN, held_offset = NAN, disturbed_at = NAN, max_cube_z = NAN, aim_error = NAN;
    const double start = clock_.now();
    // 방향을 정하지 않으면 회차마다 90도씩 돌린다. 큐브의 옆면과 손가락 쪽을 모두 겪게 하려는 것이다.
    const double push_deg = push_direction_ >= 0.0 ? push_direction_ : 90.0 * ((index - 1) % 4);
    waitUntil([&] {
      machine.tick();
      for (; logged < machine.transitions().size(); ++logged) {
        const auto& t = machine.transitions()[logged];
        RCLCPP_INFO(node_->get_logger(), "[%d] %6.2f s  %s -> %s", index, t.time,
                    toString(t.from), toString(t.to));
        if (t.to == pick_fsm::State::kGrasp)
          if (const auto cube = truePose())
            aim_error = pick_fsm::horizontalDistance(*cube, machine.objectTarget()) * 1e3;
        if (t.to != pick_fsm::State::kTransport) continue;
        held_width = gripper_.width() * 1e3;
        if (const auto cube = truePose())
          held_offset = pick_fsm::distance(*cube, arm_.tcpPose()) * 1e3;
      }
      if (const auto cube = truePose()) max_cube_z = std::fmax(max_cube_z, cube->z);
      if (std::isnan(disturbed_at) && !machine.result() &&
          trigger_.ready(disturbance_, machine.state(), arm_.tcpPose(), cube_start_,
                         pick_fsm::Params{}.approach_height, gripper_.width())) {
        disturbed_at = clock_.now() - start;
        disturb(push_deg);
      }
      return machine.result().has_value();
    }, 300s);
    if (!machine.result()) {  // /clock이 멈추면 상태 머신의 시간 초과도 오지 않는다.
      arm_.stop();
      return error("시뮬레이션 시간이 멈춤");
    }
    const pick_fsm::TrialResult& r = *machine.result();
    if (!r.success) {
      // 떨어뜨린 것을 알아챈 순간에는 큐브가 아직 공중에 있을 수 있다. 멈춘 뒤의 자리를 적는다.
      const double ended = clock_.now();
      waitUntil([&] { return clock_.now() - ended > 1.0; }, 5s);
    }
    const auto cube = truePose();
    // 놓쳤는데 우연히 상자에 들어간 것은 성공이 아니다. 얼마나 되는지 알 수 있게 따로 적는다.
    const bool ended_in_box = cube && insideBox(*cube);
    const bool in_box = r.success && ended_in_box;
    const Pose at = cube.value_or(Pose{NAN, NAN, NAN, NAN});
    const bool push = disturbance_ == Disturbance::kPushApproach || disturbance_ == Disturbance::kPushDescent;
    char push_text[16] = "";
    if (push) std::snprintf(push_text, sizeof push_text, "%.3f", push_deg);
    char line[400];
    std::snprintf(line, sizeof line,
                  "%d,%s,%d,%d,%s,%s,%s,%d,%d,%.2f,%.2f,%.2f,%.2f,%.4f,%.4f,%.4f,%s,%s,%.2f,%.4f,%.0f,%d,%s,%.2f,%d",
                  index, controller_.c_str(), r.success, in_box, toString(r.failure),
                  r.success ? "" : toString(r.failed_in), r.detail.c_str(), r.retries, r.corrections,
                  r.duration, held_width, held_offset,
                  pick_fsm::horizontalDistance(at, kBoxCenter) * 1e3, at.x, at.y, at.z,
                  disturbance_name_.c_str(), push_text, disturbed_at, max_cube_z,
                  pick_fsm::Params{}.trial_timeout, r.drop_retries, pose_source_.c_str(), aim_error, ended_in_box);
    csv_ << line << std::endl;
    RCLCPP_INFO(node_->get_logger(), "%s", line);
    return in_box;
  }

 private:
  std::optional<Pose> truePose() const {
    const auto cube = truth_.objectPose();
    return cube ? std::optional(cube->pose) : std::nullopt;
  }

  // 벽시계 한도. 시뮬레이션이 죽어도 프로그램이 끝나게 한다.
  bool waitUntil(const std::function<bool()>& done, std::chrono::seconds limit) {
    const auto start = std::chrono::steady_clock::now();
    while (rclcpp::ok() && !done()) {
      if (std::chrono::steady_clock::now() - start > limit) return false;
      std::this_thread::sleep_for(20ms);  // 50 Hz
    }
    return rclcpp::ok();
  }

  void disturb(double push_deg) {
    const auto cube = truePose();
    if (disturbance_ == Disturbance::kDrop) {
      // 답을 기다리면 tick()이 멈추므로 보내기만 한다.
      scene_->set_parameters({rclcpp::Parameter("cube_friction", 0.0)});
    } else if (disturbance_ == Disturbance::kPlaceAway) {
      sendCube(pick_moveit::pushed(kBoxCenter, 0.20, 180.0));
    } else if (cube) {
      sendCube(pick_moveit::pushed(*cube, push_distance_, push_deg));
    }
  }

  // 장면이 값을 받았다고 답할 때까지 기다린다. 방해가 안 들어간 회차를 방해받은 것으로 세지 않기 위해서다.
  template <typename T>
  bool setScene(const std::string& name, T value) {
    if (!scene_->wait_for_service(5s)) return error("pick_scene 노드가 없음");
    auto future = scene_->set_parameters({rclcpp::Parameter(name, value)});
    if (future.wait_for(5s) != std::future_status::ready || !future.get().front().successful)
      return error("장면 설정을 바꾸지 못함");
    return true;
  }

  void sendCube(const Pose& pose) {
    geometry_msgs::msg::PoseStamped msg;
    msg.header.frame_id = "panda_link0";
    msg.header.stamp = node_->now();
    msg.pose.position.x = pose.x;
    msg.pose.position.y = pose.y;
    msg.pose.position.z = pose.z;
    msg.pose.orientation.w = std::cos(pose.yaw / 2);
    msg.pose.orientation.z = std::sin(pose.yaw / 2);
    reset_pub_->publish(msg);
  }

  bool error(const char* text) {
    RCLCPP_ERROR(node_->get_logger(), "%s", text);
    return false;
  }

  rclcpp::Node::SharedPtr node_;
  pick_moveit::MoveItArm& arm_;
  pick_moveit::PandaGripper& gripper_;
  pick_moveit::CubeTracker truth_;
  std::optional<pick_moveit::CubeTracker> camera_;  // 없으면 상태 머신도 정답을 쓴다.
  pick_moveit::RosClock clock_;
  pick_fsm::ControllerConfig config_;
  std::string pose_source_;
  std::string controller_;
  std::ofstream csv_;
  std::string disturbance_name_;
  Disturbance disturbance_;
  Pose cube_start_;
  pick_moveit::DisturbanceTrigger trigger_;
  double push_direction_{node_->get_parameter("push_direction").as_double()};  // [도] 음수면 정하지 않음
  double push_distance_{node_->get_parameter("push_distance").as_double()};
  double slip_friction_{node_->get_parameter("slip_friction").as_double()};
  rclcpp::AsyncParametersClient::SharedPtr scene_;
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
  node->declare_parameter("pose_source", "sim");
  node->declare_parameter("trials", 5);
  node->declare_parameter("disturbance", "none");
  node->declare_parameter("push_distance", 0.05);
  node->declare_parameter("push_direction", -1.0);
  // 실험 관리자가 회차마다 다르게 준다. 난수를 여기서 뽑으면 제어기마다 다른 배치를 받을 수 있다.
  node->declare_parameter("cube_x", 0.45);
  node->declare_parameter("cube_y", 0.0);
  node->declare_parameter("cube_yaw", 0.0);
  node->declare_parameter("slip_friction", 0.02);

  const std::string controller = node->get_parameter("controller").as_string();
  if (controller != "A" && controller != "B" && controller != "C" && controller != "D") {
    RCLCPP_ERROR(node->get_logger(), "controller는 A, B, C, D 중 하나");
    return 1;
  }
  if (!pick_moveit::parseDisturbance(node->get_parameter("disturbance").as_string())) {
    RCLCPP_ERROR(node->get_logger(), "모르는 disturbance. 목록은 disturbance.hpp에 있습니다.");
    return 1;
  }
  const std::string pose_source = node->get_parameter("pose_source").as_string();
  if (pose_source != "sim" && pose_source != "camera") {
    RCLCPP_ERROR(node->get_logger(), "pose_source는 sim 또는 camera");
    return 1;
  }
  if (pose_source == "camera" && node->get_parameter("disturbance").as_string() == "tracker_lost") {
    // 이 방해는 정답 토픽을 끊는다. 카메라 위치에는 영향이 없어 방해받은 것으로 잘못 기록된다.
    RCLCPP_ERROR(node->get_logger(), "tracker_lost는 pose_source가 sim일 때만 쓸 수 있음");
    return 1;
  }
  const auto config = controller == "A"   ? pick_fsm::ControllerConfig::A()
                      : controller == "B" ? pick_fsm::ControllerConfig::B()
                      : controller == "C" ? pick_fsm::ControllerConfig::C()
                                          : pick_fsm::ControllerConfig::D();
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
