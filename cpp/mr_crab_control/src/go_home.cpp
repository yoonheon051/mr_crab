// go_home (C++): 팔 4축을 자세 파일(home.json) 자세로 천천히 이동시키고, 도착하면 0으로 종료한다. 그리퍼는 건드리지 않는다.
// go_home.py 와 같은 순서·시간 제한·종료 코드:
//   0 완료 또는 이미 홈   1 /joint_states 또는 액션 서버 없음(자세 파일 오류 포함)   2 목표 거부
//   3 시간 내 완료되지 않음   4 컨트롤러가 실패를 알림   130 Ctrl+C / 종료 신호로 중단
// stop.sh 는 이 코드가 0 일 때만 "전원을 꺼도 됩니다"를 띄운다.
//
// 사용: go_home home.json [--ros-args -p max_speed:=0.35 -p min_time:=3.0 -p max_time:=20.0]
//       (자세 파일은 -p pose_file:=... 로도 줄 수 있다)
#include <chrono>
#include <cstdio>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "mr_crab_control/go_home_core.hpp"

using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
using namespace std::chrono_literals;

namespace
{
constexpr int kInterrupted = 130;

int run(const rclcpp::Node::SharedPtr & node, const std::string & pose_arg)
{
  std::string pose_file = node->declare_parameter<std::string>("pose_file", "");
  if (!pose_arg.empty()) {pose_file = pose_arg;}
  mr_crab::HomeParams p;
  p.max_speed = node->declare_parameter("max_speed", p.max_speed);
  p.min_time = node->declare_parameter("min_time", p.min_time);
  p.max_time = node->declare_parameter("max_time", p.max_time);

  mr_crab::PoseList home;
  std::string err;
  if (pose_file.empty()) {
    std::fprintf(stderr, "go_home: 자세 파일을 주세요 (예: go_home home.json).\n");
    return 1;
  }
  if (!mr_crab::load_pose_file(pose_file, home, err)) {
    std::fprintf(stderr, "go_home: 자세 파일 오류 — %s\n", err.c_str());
    return 1;
  }

  std::map<std::string, double> state;
  auto sub = node->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", 10, [&state](sensor_msgs::msg::JointState::ConstSharedPtr m) {
      for (size_t i = 0; i < m->name.size() && i < m->position.size(); ++i) {state[m->name[i]] = m->position[i];}
    });
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  const auto t0 = std::chrono::steady_clock::now();
  while (rclcpp::ok() && !mr_crab::has_all_joints(home, state) && std::chrono::steady_clock::now() - t0 < 5s) {
    exec.spin_once(100ms);
  }
  if (!rclcpp::ok()) {return kInterrupted;}
  if (!mr_crab::has_all_joints(home, state)) {
    std::fprintf(stderr, "go_home: /joint_states를 받지 못해 홈 이동을 건너뜁니다.\n");
    return 1;
  }

  auto client = rclcpp_action::create_client<FollowJointTrajectory>(node, "/arm_controller/follow_joint_trajectory");
  if (!client->wait_for_action_server(5s)) {
    if (!rclcpp::ok()) {return kInterrupted;}
    std::fprintf(stderr, "go_home: arm_controller 액션 서버가 없어 홈 이동을 건너뜁니다.\n");
    return 1;
  }

  exec.spin_some();   // 서버를 기다리는 동안 들어온 최신 관절 위치
  const mr_crab::HomePlan plan = mr_crab::plan_home(home, state, p);
  if (plan.already_home) {
    std::printf("go_home: 이미 홈 자세입니다.\n");
    return 0;
  }

  FollowJointTrajectory::Goal goal;
  trajectory_msgs::msg::JointTrajectoryPoint pt;
  for (const auto & kv : home) {
    goal.trajectory.joint_names.push_back(kv.first);
    pt.positions.push_back(kv.second);
  }
  const double T = plan.duration;
  pt.time_from_start.sec = static_cast<int32_t>(T);
  pt.time_from_start.nanosec = static_cast<uint32_t>((T - static_cast<int32_t>(T)) * 1e9);
  goal.trajectory.points.push_back(pt);

  std::printf("go_home: 홈으로 이동 (%.1f초, 최대 변위 %.2frad)\n", T, plan.delta);
  std::fflush(stdout);
  auto send = client->async_send_goal(goal);
  if (exec.spin_until_future_complete(send, 5s) != rclcpp::FutureReturnCode::SUCCESS) {
    if (!rclcpp::ok()) {return kInterrupted;}
    std::fprintf(stderr, "go_home: 목표가 거부되었습니다.\n");
    return 2;
  }
  auto handle = send.get();
  if (!handle) {
    std::fprintf(stderr, "go_home: 목표가 거부되었습니다.\n");
    return 2;
  }
  auto res = client->async_get_result(handle);
  const auto wait = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(T + 5.0));
  if (exec.spin_until_future_complete(res, wait) != rclcpp::FutureReturnCode::SUCCESS) {
    if (!rclcpp::ok()) {return kInterrupted;}
    std::fprintf(stderr, "go_home: 시간 내에 완료되지 않았습니다.\n");
    return 3;
  }
  const auto result = res.get();
  const int code = result.result ? result.result->error_code : -1;
  // 0 이 아니면 stop.sh 가 "전원을 꺼도 됩니다" 대신 자세 확인 경고를 띄우도록 실패 코드로 끝낸다.
  // go_home.py 는 error_code 만 보지만, 여기서는 목표가 취소·중단된 경우(error_code 가 0 이어도)도 실패로 본다.
  if (code != 0 || result.code != rclcpp_action::ResultCode::SUCCEEDED) {
    std::fprintf(stderr, "go_home: 컨트롤러 error_code=%d (홈에 도착하지 못했을 수 있음)\n", code);
    return 4;
  }
  std::printf("go_home: 완료\n");
  return 0;
}
}  // namespace

int main(int argc, char ** argv)
{
  const std::vector<std::string> args = rclcpp::init_and_remove_ros_arguments(argc, argv);
  const std::string pose_arg = args.size() > 1 ? args[1] : "";
  int rc;
  {
    auto node = std::make_shared<rclcpp::Node>("go_home");
    rc = run(node, pose_arg);
  }
  rclcpp::shutdown();
  return rc;
}
