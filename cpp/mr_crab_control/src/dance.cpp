// dance (C++): 팔 4축 춤 동작에 맞춰 그리퍼를 열고 닫고, 마지막에 자세 파일(home.json) 자세로 돌아온다.
// dance.py 와 같은 안무·속도·순서·시간 제한. 종료 코드:
//   0 완료   1 /joint_states 또는 액션 서버 없음(자세 파일 오류 포함)   2 목표 거부   3 시간 내 완료되지 않음
//   4 컨트롤러가 실패를 알림 (dance.py 는 이때도 0)   130 Ctrl+C / 종료 신호로 중단
// Ctrl+C 로 끝내도 이미 보낸 궤적은 컨트롤러가 끝까지 실행한다 (dance.py 와 같음).
//
// 사용: dance home.json [--ros-args -p max_speed:=1.2 -p min_step:=0.7]
#include <chrono>
#include <cstdio>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <control_msgs/action/gripper_command.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "mr_crab_control/dance_core.hpp"
#include "mr_crab_control/go_home_core.hpp"

using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
using GripperCommand = control_msgs::action::GripperCommand;
using namespace std::chrono_literals;

namespace
{
constexpr int kInterrupted = 130;
const char * const kJoints[4] = {"joint1", "joint2", "joint3", "joint4"};

builtin_interfaces::msg::Duration to_duration(double t)
{
  builtin_interfaces::msg::Duration d;
  d.sec = static_cast<int32_t>(t);
  d.nanosec = static_cast<uint32_t>((t - static_cast<int32_t>(t)) * 1e9);
  return d;
}

int run(const rclcpp::Node::SharedPtr & node, const std::string & pose_arg)
{
  std::string pose_file = node->declare_parameter<std::string>("pose_file", "");
  if (!pose_arg.empty()) {pose_file = pose_arg;}
  mr_crab::DanceParams p;
  p.max_speed = node->declare_parameter("max_speed", p.max_speed);
  p.min_step = node->declare_parameter("min_step", p.min_step);

  // 마지막에 돌아갈 자세 (joint1~4 가 모두 있어야 한다)
  if (pose_file.empty()) {
    std::fprintf(stderr, "dance: 자세 파일을 주세요 (예: dance home.json).\n");
    return 1;
  }
  mr_crab::PoseList file;
  std::string err;
  if (!mr_crab::load_pose_file(pose_file, file, err)) {
    std::fprintf(stderr, "dance: 자세 파일 오류 — %s\n", err.c_str());
    return 1;
  }
  const std::map<std::string, double> by_name(file.begin(), file.end());
  mr_crab::Pose4 home{};
  for (int j = 0; j < 4; ++j) {
    const auto it = by_name.find(kJoints[j]);
    if (it == by_name.end()) {
      std::fprintf(stderr, "dance: 자세 파일에 %s 가 없습니다.\n", kJoints[j]);
      return 1;
    }
    home[j] = it->second;
  }

  std::map<std::string, double> state;
  auto sub = node->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", 10, [&state](sensor_msgs::msg::JointState::ConstSharedPtr m) {
      for (size_t i = 0; i < m->name.size() && i < m->position.size(); ++i) {state[m->name[i]] = m->position[i];}
    });
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  const auto have_all = [&state] {
      for (const char * n : kJoints) {
        if (!state.count(n)) {return false;}
      }
      return true;
    };
  const auto t0 = std::chrono::steady_clock::now();
  while (rclcpp::ok() && !have_all() && std::chrono::steady_clock::now() - t0 < 5s) {exec.spin_once(100ms);}
  if (!rclcpp::ok()) {return kInterrupted;}
  if (!have_all()) {
    std::fprintf(stderr, "dance: /joint_states를 받지 못했습니다.\n");
    return 1;
  }

  auto arm = rclcpp_action::create_client<FollowJointTrajectory>(node, "/arm_controller/follow_joint_trajectory");
  auto gripper = rclcpp_action::create_client<GripperCommand>(node, "/gripper_controller/gripper_cmd");
  if (!arm->wait_for_action_server(5s)) {
    if (!rclcpp::ok()) {return kInterrupted;}
    std::fprintf(stderr, "dance: arm_controller 액션 서버가 없습니다.\n");
    return 1;
  }
  if (!gripper->wait_for_action_server(5s)) {
    if (!rclcpp::ok()) {return kInterrupted;}
    std::fprintf(stderr, "dance: gripper_controller 액션 서버가 없습니다.\n");
    return 1;
  }

  // dance.py 처럼 /joint_states 를 처음 다 받았을 때의 자세에서 시작한다
  const mr_crab::Pose4 start{state["joint1"], state["joint2"], state["joint3"], state["joint4"]};
  const auto steps = mr_crab::default_choreography(home);
  const mr_crab::DancePlan plan = mr_crab::plan_dance(steps, start, p);

  FollowJointTrajectory::Goal goal;
  goal.trajectory.joint_names.assign(kJoints, kJoints + 4);
  for (const auto & pt : plan.points) {
    trajectory_msgs::msg::JointTrajectoryPoint m;
    m.positions.assign(pt.pose.begin(), pt.pose.end());
    m.time_from_start = to_duration(pt.t);
    goal.trajectory.points.push_back(m);
  }

  std::printf("dance: 시작 (총 %.1f초, %zu개 동작, 그리퍼 %zu회)\n", plan.total, steps.size(), plan.grips.size());
  std::fflush(stdout);
  auto send = arm->async_send_goal(goal);
  if (exec.spin_until_future_complete(send, 5s) != rclcpp::FutureReturnCode::SUCCESS) {
    if (!rclcpp::ok()) {return kInterrupted;}
    std::fprintf(stderr, "dance: 목표가 거부되었습니다.\n");
    return 2;
  }
  auto handle = send.get();
  if (!handle) {
    std::fprintf(stderr, "dance: 목표가 거부되었습니다.\n");
    return 2;
  }
  const auto started = std::chrono::steady_clock::now();
  auto res = arm->async_get_result(handle);
  const auto elapsed = [&started] {
      return std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    };

  // 팔이 움직이는 동안 정해진 시각에 그리퍼 명령을 보낸다 (결과는 기다리지 않는다)
  size_t next = 0;
  while (rclcpp::ok() && res.wait_for(0s) != std::future_status::ready && elapsed() < plan.total + 5.0) {
    while (next < plan.grips.size() && elapsed() >= plan.grips[next].t) {
      GripperCommand::Goal g;
      g.command.position = plan.grips[next++].position;
      g.command.max_effort = 0.0;
      gripper->async_send_goal(g);
    }
    exec.spin_once(20ms);
  }
  if (!rclcpp::ok()) {return kInterrupted;}
  if (res.wait_for(0s) != std::future_status::ready) {
    std::fprintf(stderr, "dance: 시간 내에 완료되지 않았습니다.\n");
    return 3;
  }
  const auto result = res.get();
  const int code = result.result ? result.result->error_code : -1;
  if (code != 0 || result.code != rclcpp_action::ResultCode::SUCCEEDED) {
    std::fprintf(stderr, "dance: 컨트롤러 error_code=%d\n", code);
    return 4;
  }
  std::printf("dance: 완료 (홈 자세로 복귀)\n");
  return 0;
}
}  // namespace

int main(int argc, char ** argv)
{
  const std::vector<std::string> args = rclcpp::init_and_remove_ros_arguments(argc, argv);
  const std::string pose_arg = args.size() > 1 ? args[1] : "";
  int rc;
  {
    auto node = std::make_shared<rclcpp::Node>("dance");
    rc = run(node, pose_arg);
  }
  rclcpp::shutdown();
  return rc;
}
