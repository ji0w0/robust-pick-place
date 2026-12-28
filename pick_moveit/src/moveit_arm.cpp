#include "pick_moveit/moveit_arm.hpp"

#include <tf2_eigen/tf2_eigen.hpp>

#include "pick_moveit/tcp_geometry.hpp"

namespace pick_moveit {

using pick_fsm::MotionStatus;
using namespace std::chrono_literals;

namespace {
constexpr char kGroup[] = "panda_arm";
constexpr char kBase[] = "panda_link0";
constexpr char kTip[] = "panda_link8";
constexpr char kHand[] = "panda_hand";
constexpr double kArrivalTolerance = 0.01;  // [rad] 관절 하나의 허용 오차 [추측]
}  // namespace

MoveItArm::MoveItArm(const rclcpp::Node::SharedPtr& node, ArmOptions options)
    : logger_(node->get_logger()),
      options_(std::move(options)),
      group_(node, kGroup),
      robot_state_(group_.getRobotModel()) {
  // IK는 panda_link8 기준으로 풀린다. link8과 손은 45도 돌아가 있으므로 모델에서 읽어 온다.
  robot_state_.setToDefaultValues();
  robot_state_.update();
  const Eigen::Isometry3d tip_to_hand =
      robot_state_.getGlobalLinkTransform(kTip).inverse() * robot_state_.getGlobalLinkTransform(kHand);
  tip_to_tcp_ = tip_to_hand * Eigen::Translation3d(0.0, 0.0, kHandToTcp);

  group_.setPoseReferenceFrame(kBase);
  group_.setEndEffectorLink(kTip);
  group_.setMaxVelocityScalingFactor(options_.velocity_scale);
  group_.setMaxAccelerationScalingFactor(options_.acceleration_scale);
  group_.setPlanningTime(3.0);

  execute_client_ = rclcpp_action::create_client<ExecuteTrajectory>(node, "execute_trajectory");
  joint_sub_ = node->create_subscription<sensor_msgs::msg::JointState>(
      "joint_states", 10, [this](const sensor_msgs::msg::JointState& msg) { onJointState(msg); });
  worker_ = std::thread([this] { workerLoop(); });
}

MoveItArm::~MoveItArm() {
  stop();
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    shutdown_ = true;
  }
  wake_.notify_all();
  worker_.join();
}

void MoveItArm::startMove(const pick_fsm::Pose& target) {
  Command command;
  command.pose = target;
  submit(std::move(command));
}

void MoveItArm::startNamed(const std::string& name) {
  Command command;
  command.named = name;
  submit(std::move(command));
}

void MoveItArm::submit(Command command) {
  std::lock_guard<std::mutex> lock(command_mutex_);
  command.id = ++latest_id_;  // 실행 중인 이전 명령은 execute()가 번호를 보고 세운다.
  pending_ = std::move(command);
  status_ = MotionStatus::kRunning;  // 이전 명령의 성공이 남아 있으면 안 된다.
  wake_.notify_all();
}

void MoveItArm::stop() {
  std::lock_guard<std::mutex> lock(command_mutex_);
  // 번호를 올려 두면 계획 중이던 명령도 실행 직전에 버려진다.
  // MoveGroupInterface::stop()만 쓰면 계획 중에 부른 정지가 무시된다.
  ++latest_id_;
  pending_.reset();
  group_.stop();
  if (status_ == MotionStatus::kRunning) status_ = MotionStatus::kExecutionFailed;
}

void MoveItArm::workerLoop() {
  while (true) {
    Command command;
    {
      std::unique_lock<std::mutex> lock(command_mutex_);
      wake_.wait(lock, [this] { return shutdown_ || pending_; });
      if (shutdown_) return;
      command = std::move(*pending_);
      pending_.reset();
    }
    run(command);
  }
}

void MoveItArm::run(const Command& command) {
  moveit_msgs::msg::RobotTrajectory trajectory;
  if (!plan(command, trajectory)) {
    finish(command.id, MotionStatus::kPlanFailed);
    return;
  }
  finish(command.id, execute(command.id, trajectory) ? MotionStatus::kSucceeded
                                                     : MotionStatus::kExecutionFailed);
}

void MoveItArm::finish(std::uint64_t id, MotionStatus status) {
  std::lock_guard<std::mutex> lock(command_mutex_);
  if (id == latest_id_) status_ = status;  // 그 사이 새 명령이나 stop()이 왔으면 버린다.
}

bool MoveItArm::plan(const Command& command, moveit_msgs::msg::RobotTrajectory& trajectory) {
  group_.setStartStateToCurrentState();
  if (command.pose) {
    const geometry_msgs::msg::Pose tip = tf2::toMsg(toIsometry(*command.pose) * tip_to_tcp_.inverse());
    const auto measured = measuredTcp();
    if (measured && tilt(*measured) < 0.05 && isVerticalMove(toPose(*measured), *command.pose)) {
      const double fraction = group_.computeCartesianPath({tip}, 0.005, trajectory);
      // 직선이 끝까지 안 되면 돌아가는 경로로 바꾸지 않고 실패로 알린다. 물체를 칠 수 있기 때문이다.
      if (fraction < 0.999) RCLCPP_WARN(logger_, "직선 경로를 %.0f%%만 찾음", fraction * 100.0);
      return fraction >= 0.999;
    }
    group_.setPoseTarget(tip, kTip);
  } else if (!group_.setNamedTarget(command.named)) {
    RCLCPP_ERROR(logger_, "저장된 자세가 없음: %s", command.named.c_str());
    return false;
  }
  // 저장된 자세로 갈 때는 출발 자세를 믿을 수 없으므로 충돌을 피하는 OMPL을 쓴다.
  const bool ptp = command.pose && options_.planner == "ptp";
  group_.setPlanningPipelineId(ptp ? "pilz_industrial_motion_planner" : "ompl");
  group_.setPlannerId(ptp ? "PTP" : "");
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  const bool planned = static_cast<bool>(group_.plan(plan));
  trajectory = std::move(plan.trajectory);
  return planned;
}

bool MoveItArm::execute(std::uint64_t id, const moveit_msgs::msg::RobotTrajectory& trajectory) {
  if (!execute_client_->wait_for_action_server(2s)) return false;
  ExecuteTrajectory::Goal goal;
  goal.trajectory = trajectory;
  std::shared_future<GoalHandle::SharedPtr> accepted;
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    if (id != latest_id_) return false;
    accepted = execute_client_->async_send_goal(goal);
  }
  if (accepted.wait_for(5s) != std::future_status::ready || !accepted.get()) return false;
  const auto result = execute_client_->async_get_result(accepted.get());
  // 제한 시간은 두지 않는다. 멈춘 실행은 상태 머신의 시간 초과가 stop()으로 끊는다.
  while (result.wait_for(50ms) != std::future_status::ready) {
    if (!rclcpp::ok()) return false;
    // 액션 취소로는 팔이 서지 않는다. move_group 2.12.4는 실행이 끝날 때까지 취소 요청을
    // 처리하지 못한다. 그래서 정지 토픽을 쓰고, 시작 직전에 보낸 정지가 묻힐 수 있어 반복한다.
    if (!isLatest(id)) group_.stop();
  }
  if (result.get().code != rclcpp_action::ResultCode::SUCCEEDED ||
      result.get().result->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
    return false;
  return waitForArrival(id, trajectory.joint_trajectory);
}

bool MoveItArm::isLatest(std::uint64_t id) {
  std::lock_guard<std::mutex> lock(command_mutex_);
  return id == latest_id_;
}

// 예제의 팔 제어기는 허용 오차가 0(검사 안 함)이라, 정해진 시간이 지나면 팔이 덜 왔어도
// 성공이라고 답한다. 그래서 측정한 관절값으로 도착을 다시 확인한다.
bool MoveItArm::waitForArrival(std::uint64_t id, const trajectory_msgs::msg::JointTrajectory& trajectory) {
  if (trajectory.points.empty()) return true;
  const auto deadline = std::chrono::steady_clock::now() + 3s;
  double error = 0.0;  // 가장 많이 벗어난 관절의 (측정 - 목표)
  std::string worst;
  while (rclcpp::ok() && isLatest(id)) {
    error = 0.0;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      for (std::size_t i = 0; i < trajectory.joint_names.size(); ++i) {
        const double measured = robot_state_.getVariablePosition(trajectory.joint_names[i]);
        const double difference = measured - trajectory.points.back().positions[i];
        if (std::abs(difference) <= std::abs(error)) continue;
        error = difference;
        worst = trajectory.joint_names[i];
      }
    }
    if (std::abs(error) < kArrivalTolerance) return true;
    if (std::chrono::steady_clock::now() > deadline) break;
    std::this_thread::sleep_for(10ms);
  }
  RCLCPP_WARN(logger_, "도착하지 못함. %s 오차 %.3f rad", worst.c_str(), error);
  return false;
}

void MoveItArm::onJointState(const sensor_msgs::msg::JointState& msg) {
  // 예제는 팔과 손가락 관절을 서로 다른 메시지로 보낸다. 팔 관절이 있는 것만 쓴다.
  if (std::find(msg.name.begin(), msg.name.end(), "panda_joint1") == msg.name.end()) return;
  std::lock_guard<std::mutex> lock(state_mutex_);
  max_joint_speed_ = 0.0;
  for (std::size_t i = 0; i < msg.name.size() && i < msg.position.size(); ++i) {
    if (msg.name[i].rfind("panda_joint", 0) != 0) continue;
    robot_state_.setVariablePosition(msg.name[i], msg.position[i]);
    if (i < msg.velocity.size())
      max_joint_speed_ = std::max(max_joint_speed_, std::abs(msg.velocity[i]));
  }
  has_state_ = true;
}

std::optional<Eigen::Isometry3d> MoveItArm::measuredTcp() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!has_state_) return std::nullopt;
  moveit::core::RobotState state(robot_state_);
  state.update();
  return state.getGlobalLinkTransform(kBase).inverse() * state.getGlobalLinkTransform(kTip) * tip_to_tcp_;
}

pick_fsm::Pose MoveItArm::tcpPose() const {
  const auto tcp = measuredTcp();
  return tcp ? toPose(*tcp) : pick_fsm::Pose{};
}

double MoveItArm::maxJointSpeed() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return max_joint_speed_;
}

}  // namespace pick_moveit
