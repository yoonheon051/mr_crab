// music_dance (C++): 박자 파일(music_beats.py 가 만듦)에 맞춰 춤추고, 음악이 있으면 ffplay 로 같이 튼다.
// 안무는 music_core (cheolpuduck https://github.com/yoonheon051/cheolpuduck 의 choreo.py 를 OMX 에 맞춤).
//
//   python3 music_beats.py song.mp3 > song.beats.csv
//   ros2 run mr_crab_control music_dance song.beats.csv [--ros-args -p amp:=0.6 -p latency:=0.1 -p mute:=false]
//
// 1. 지금 자세 → 기준 자세(READY)로 천천히 이동
// 2. 곡 시각 0 에 맞춰 음악 재생 (소리가 실제로 나는 지연 latency 만큼 먼저 튼다)
// 3. 박자·세기에 맞춘 궤적 하나를 보내고, 박마다 그리퍼를 닫고 연다
// 4. 곡이 끝나면 기준 자세에서 멈춘다
//
// 곡이 길어 dance 와 달리 Ctrl+C·종료 신호를 받으면 궤적을 취소해 그 자리에서 멈추고(음악도 끔) 130 으로 끝난다.
// 종료 코드: 0 완료  1 준비 안 됨(박자 파일·/joint_states·액션 서버)  2 거부  3 시간 초과  4 컨트롤러 실패  130 중단
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <map>
#include <memory>
#include <string>
#include <vector>

#ifndef _WIN32
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
extern char ** environ;
#endif

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <control_msgs/action/gripper_command.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "mr_crab_control/music_core.hpp"

using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
using GripperCommand = control_msgs::action::GripperCommand;
using namespace std::chrono_literals;

namespace
{
constexpr int kInterrupted = 130;
std::atomic<bool> g_stop{false};

void on_signal(int) {g_stop = true;}

builtin_interfaces::msg::Duration to_duration(double t)
{
  builtin_interfaces::msg::Duration d;
  d.sec = static_cast<int32_t>(t);
  d.nanosec = static_cast<uint32_t>((t - static_cast<int32_t>(t)) * 1e9);
  return d;
}

/// ffplay 로 음악 재생. ffplay 가 없거나 실패하면 소리 없이 진행
class Player
{
public:
  bool start(const std::string & path)
  {
#ifndef _WIN32
    std::vector<std::string> args{"ffplay", "-nodisp", "-autoexit", "-loglevel", "quiet", path};
    std::vector<char *> argv;
    for (auto & a : args) {argv.push_back(a.data());}
    argv.push_back(nullptr);
    if (posix_spawnp(&pid_, "ffplay", nullptr, nullptr, argv.data(), environ) != 0) {
      pid_ = -1;
      return false;
    }
    return true;
#else
    (void)path;
    return false;
#endif
  }
  void stop()
  {
#ifndef _WIN32
    if (pid_ > 0) {
      if (waitpid(pid_, nullptr, WNOHANG) == 0) {
        kill(pid_, SIGTERM);
        waitpid(pid_, nullptr, 0);
      }
      pid_ = -1;
    }
#endif
  }
  ~Player() {stop();}

private:
#ifndef _WIN32
  pid_t pid_ = -1;
#endif
};

int run(const rclcpp::Node::SharedPtr & node, const std::string & beats_arg)
{
  std::string beats_file = node->declare_parameter<std::string>("beats_file", "");
  if (!beats_arg.empty()) {beats_file = beats_arg;}
  mr_crab::MusicDanceParams p;
  p.amp = node->declare_parameter("amp", p.amp);
  p.max_speed = node->declare_parameter("max_speed", p.max_speed);
  p.gripper = node->declare_parameter("gripper", p.gripper);
  const double latency = node->declare_parameter("latency", 0.1);   // 음악을 틀고 소리가 나기까지 (s)
  const bool mute = node->declare_parameter("mute", false);

  if (beats_file.empty()) {
    std::fprintf(stderr, "music_dance: 박자 파일을 주세요 (예: music_dance song.beats.csv).\n");
    return 1;
  }
  mr_crab::BeatMap bm;
  std::string err;
  if (!mr_crab::load_beat_file(beats_file, bm, err)) {
    std::fprintf(stderr, "music_dance: 박자 파일 오류 — %s\n", err.c_str());
    return 1;
  }

  std::map<std::string, double> state;
  auto sub = node->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", 10, [&state](sensor_msgs::msg::JointState::ConstSharedPtr m) {
      for (size_t i = 0; i < m->name.size() && i < m->position.size(); ++i) {state[m->name[i]] = m->position[i];}
    });
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  const auto have_all = [&state] {
      for (const char * n : mr_crab::kArmJoints) {
        if (!state.count(n)) {return false;}
      }
      return true;
    };
  const auto t0 = std::chrono::steady_clock::now();
  while (!g_stop && !have_all() && std::chrono::steady_clock::now() - t0 < 5s) {exec.spin_once(100ms);}
  if (g_stop) {return kInterrupted;}
  if (!have_all()) {
    std::fprintf(stderr, "music_dance: /joint_states를 받지 못했습니다.\n");
    return 1;
  }
  auto arm = rclcpp_action::create_client<FollowJointTrajectory>(node, "/arm_controller/follow_joint_trajectory");
  auto gripper = rclcpp_action::create_client<GripperCommand>(node, "/gripper_controller/gripper_cmd");
  if (!arm->wait_for_action_server(5s)) {
    std::fprintf(stderr, "music_dance: arm_controller 액션 서버가 없습니다.\n");
    return g_stop ? kInterrupted : 1;
  }
  if (p.gripper && !gripper->wait_for_action_server(5s)) {
    std::fprintf(stderr, "music_dance: gripper_controller 액션 서버가 없습니다 (-p gripper:=false 로 그리퍼 없이).\n");
    return g_stop ? kInterrupted : 1;
  }

  exec.spin_some();
  const mr_crab::Joints start{state["joint1"], state["joint2"], state["joint3"], state["joint4"]};
  const mr_crab::MusicPlan mp = mr_crab::plan_music_dance(bm, start, p);
  const mr_crab::DancePlan & plan = mp.plan;
  FollowJointTrajectory::Goal goal;
  goal.trajectory.joint_names.assign(mr_crab::kArmJoints, mr_crab::kArmJoints + 4);
  for (const auto & pt : plan.points) {
    trajectory_msgs::msg::JointTrajectoryPoint m;
    m.positions.assign(pt.pose.begin(), pt.pose.end());
    m.time_from_start = to_duration(pt.t);
    goal.trajectory.points.push_back(m);
  }

  const bool with_audio = !bm.audio.empty() && !mute;
  std::printf("music_dance: %s %.0fs, %.0f BPM%s, 비트 %zu개 → 궤적 %.1f초 (점 %zu개, 그리퍼 %zu회, 최고 %.2f rad/s)\n",
    bm.audio.empty() ? "메트로놈" : bm.audio.c_str(), bm.duration, bm.tempo, bm.half_time ? " (half-time)" : "",
    bm.beats.size(), plan.total, plan.points.size(), plan.grips.size(), mr_crab::max_joint_speed(plan, start));
  std::fflush(stdout);

  auto send = arm->async_send_goal(goal);
  if (exec.spin_until_future_complete(send, 5s) != rclcpp::FutureReturnCode::SUCCESS || !send.get()) {
    std::fprintf(stderr, "music_dance: 목표가 거부되었습니다.\n");
    return g_stop ? kInterrupted : 2;
  }
  auto handle = send.get();
  const auto started = std::chrono::steady_clock::now();
  auto res = arm->async_get_result(handle);
  const auto elapsed = [&started] {
      return std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    };

  Player player;
  bool audio_started = !with_audio;
  size_t next = 0;
  while (!g_stop && res.wait_for(0s) != std::future_status::ready && elapsed() < plan.total + 5.0) {
    if (!audio_started && elapsed() >= mp.song_start - latency) {
      audio_started = true;
      if (!player.start(bm.audio)) {
        std::fprintf(stderr, "music_dance: ffplay 를 실행하지 못해 소리 없이 춤춥니다 (sudo apt install ffmpeg).\n");
      }
    }
    while (next < plan.grips.size() && elapsed() >= plan.grips[next].t) {
      GripperCommand::Goal g;
      g.command.position = plan.grips[next++].position;
      g.command.max_effort = 0.0;
      gripper->async_send_goal(g);
    }
    exec.spin_once(10ms);
  }
  player.stop();
  if (g_stop) {   // 곡이 길어 그 자리에서 멈춘다
    std::printf("music_dance: 중단 — 궤적을 취소합니다.\n");
    auto cancel = arm->async_cancel_goal(handle);
    exec.spin_until_future_complete(cancel, 2s);
    return kInterrupted;
  }
  if (res.wait_for(0s) != std::future_status::ready) {
    std::fprintf(stderr, "music_dance: 시간 내에 완료되지 않았습니다.\n");
    return 3;
  }
  const auto result = res.get();
  const int code = result.result ? result.result->error_code : -1;
  if (code != 0 || result.code != rclcpp_action::ResultCode::SUCCEEDED) {
    std::fprintf(stderr, "music_dance: 컨트롤러 error_code=%d\n", code);
    return 4;
  }
  std::printf("music_dance: 완료\n");
  return 0;
}
}  // namespace

int main(int argc, char ** argv)
{
  // 신호는 직접 받는다: rclcpp 기본 처리는 컨텍스트를 바로 닫아 취소 요청을 보낼 수 없다
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  const std::vector<std::string> args = rclcpp::remove_ros_arguments(argc, argv);
  const std::string beats_arg = args.size() > 1 ? args[1] : "";
  int rc;
  {
    auto node = std::make_shared<rclcpp::Node>("music_dance");
    rc = run(node, beats_arg);
  }
  rclcpp::shutdown();
  return rc;
}
