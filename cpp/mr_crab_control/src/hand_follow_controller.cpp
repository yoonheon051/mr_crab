// hand_follow_controller: 손 따라가기의 제어 부분 (C++). 인식·제스처는 hand_follow.py --cpp 가 맡는다.
//
//   hand_follow.py --cpp ── /hand_follow/observation (Float64MultiArray) ──▶ 이 노드 ── /arm_controller/joint_trajectory ──▶ 팔
//                       ◀── /hand_follow/controller_state (String: 앞뒤 이동 상태) ──
//   /joint_states ──▶ 이 노드
//
// observation.data = [t, dt, x, y, size, flags]   (flags 는 follow_core.hpp 의 ObsFlag)
// 매개변수는 hand_follow.py 의 명령행 옵션과 같은 이름(-는 _)·기본값이고, 팔꿈치 특이점 감속 매개변수가 더 있다.
#include <cstdio>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>

#include <builtin_interfaces/msg/duration.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include "mr_crab_control/follow_core.hpp"

namespace
{
const char * const kArm[4] = {"joint1", "joint2", "joint3", "joint4"};

int joint_index(const std::string & name)
{
  for (int i = 0; i < 4; ++i) {
    if (name == kArm[i]) {return i;}
  }
  throw std::invalid_argument("관절 이름은 joint1~joint4 중 하나여야 합니다: " + name);
}
}  // namespace

class HandFollowController : public rclcpp::Node
{
public:
  HandFollowController()
  : Node("hand_follow_controller"), ctrl_(read_params())
  {
    obs_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      "/hand_follow/observation", 10, [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr m) {on_obs(*m);});
    js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10, [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {on_joints(*m);});
    traj_pub_ = create_publisher<trajectory_msgs::msg::JointTrajectory>("/arm_controller/joint_trajectory", 10);
    state_pub_ = create_publisher<std_msgs::msg::String>("/hand_follow/controller_state", 10);

    const std::string log_path = declare_parameter<std::string>("log", "");
    if (!log_path.empty()) {
      log_.open(log_path);
      log_ << "t,raw_x,raw_y,raw_size,x,y,size,vel_pan,vel_tilt,vel_depth,t_j1,t_j2,t_j3,t_j4,"
        "c_j1,c_j2,c_j3,c_j4,published,elbow_s\n";
    }
    const auto & p = ctrl_.params();
    RCLCPP_INFO(get_logger(), "시작. 팔꿈치 특이점 감속 %s (경계 %.2f, 감속 시작 %.2f)",
      p.avoid_elbow ? "켬" : "끔", p.elbow_stop, p.elbow_stop * p.influence_factor);
  }

private:
  mr_crab::Params read_params()
  {
    mr_crab::Params p;
    p.pan_joint = joint_index(declare_parameter<std::string>("pan_joint", "joint1"));
    p.tilt_joint = joint_index(declare_parameter<std::string>("tilt_joint", "joint4"));
    p.pan_sign = declare_parameter("pan_sign", p.pan_sign);
    p.tilt_sign = declare_parameter("tilt_sign", p.tilt_sign);
    p.gain = declare_parameter("gain", p.gain);
    p.max_rate = declare_parameter("max_rate", p.max_rate);
    p.deadband = declare_parameter("deadband", p.deadband);
    p.pan_range = declare_parameter("pan_range", p.pan_range);
    p.tilt_min = declare_parameter("tilt_min", p.tilt_min);
    p.tilt_max = declare_parameter("tilt_max", p.tilt_max);
    p.depth = !declare_parameter("no_depth", false);
    p.depth_sign = declare_parameter("depth_sign", p.depth_sign);
    p.depth_gain = declare_parameter("depth_gain", p.depth_gain);
    p.max_depth_speed = declare_parameter("max_depth_speed", p.max_depth_speed);
    p.depth_deadband = declare_parameter("depth_deadband", p.depth_deadband);
    p.ref_size = declare_parameter("ref_size", p.ref_size);
    p.min_height = declare_parameter("min_height", p.min_height);
    p.max_travel = declare_parameter("max_travel", p.max_travel);
    p.smooth = declare_parameter("smooth", p.smooth);
    p.smooth_beta = declare_parameter("smooth_beta", p.smooth_beta);
    p.accel = declare_parameter("accel", p.accel);
    p.depth_accel = declare_parameter("depth_accel", p.depth_accel);
    p.pub_rate = declare_parameter("pub_rate", p.pub_rate);
    p.pub_eps = declare_parameter("pub_eps", p.pub_eps);
    p.horizon = declare_parameter("horizon", p.horizon);
    p.avoid_elbow = declare_parameter("avoid_elbow", p.avoid_elbow);
    p.elbow_stop = declare_parameter("elbow_stop", p.elbow_stop);
    p.influence_factor = declare_parameter("influence_factor", p.influence_factor);
    p.damper_gain = declare_parameter("damper_gain", p.damper_gain);
    p.escape_gain = declare_parameter("escape_gain", p.escape_gain);
    return p;
  }

  void on_joints(const sensor_msgs::msg::JointState & m)
  {
    for (size_t i = 0; i < m.name.size() && i < m.position.size(); ++i) {
      for (int j = 0; j < 4; ++j) {
        if (m.name[i] == kArm[j]) {
          cur_[j] = m.position[i];
          have_ |= 1u << j;
        }
      }
    }
  }

  void on_obs(const std_msgs::msg::Float64MultiArray & m)
  {
    if (m.data.size() < 6) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "observation 길이가 6보다 짧습니다 (%zu)", m.data.size());
      return;
    }
    mr_crab::Observation o;
    o.t = m.data[0];
    o.dt = m.data[1];
    o.x = m.data[2];
    o.y = m.data[3];
    o.size = m.data[4];
    o.flags = static_cast<std::uint32_t>(m.data[5]);
    const bool have_all = have_ == 0xF;
    const mr_crab::Output out = ctrl_.step(o, have_all ? &cur_ : nullptr);
    if (!out.ok) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "/joint_states 를 기다리는 중");
      return;
    }
    if (out.ref_just_set) {
      RCLCPP_INFO(get_logger(), "기준 손 크기 %.3f 로 고정. 이보다 작아지면 다가가고 커지면 물러납니다.", ctrl_.ref_size());
    }
    if (out.elbow_limited && !was_limited_) {
      RCLCPP_INFO(get_logger(), "팔꿈치 특이점 가까이 (지표 %.3f) — 앞뒤 이동을 줄입니다.", out.elbow_s);
    }
    was_limited_ = out.elbow_limited;

    const bool dry = o.flags & mr_crab::kDryRun;
    if (out.publish && !dry) {
      trajectory_msgs::msg::JointTrajectory msg;
      msg.joint_names.assign(kArm, kArm + 4);
      trajectory_msgs::msg::JointTrajectoryPoint pt;
      pt.positions.assign(out.target.begin(), out.target.end());
      const double h = ctrl_.params().horizon;
      pt.time_from_start.sec = static_cast<int32_t>(h);
      pt.time_from_start.nanosec = static_cast<uint32_t>((h - static_cast<int32_t>(h)) * 1e9);
      msg.points.push_back(pt);
      traj_pub_->publish(msg);
    }

    std_msgs::msg::String st;
    char buf[64];
    std::snprintf(buf, sizeof(buf), "size=%.2f/%.2f ", out.size, ctrl_.ref_size() > 0 ? ctrl_.ref_size() : 0.0);
    st.data = (ctrl_.params().depth ? std::string(buf) : std::string()) + ctrl_.note();
    if (ctrl_.params().avoid_elbow) {
      std::snprintf(buf, sizeof(buf), " elbow=%.2f", out.elbow_s);
      st.data += buf;
    }
    state_pub_->publish(st);

    if (log_.is_open()) {
      const auto & t = ctrl_.target();
      char line[512];
      std::snprintf(line, sizeof(line),
        "%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%d,%.5f\n",
        o.t, o.x, o.y, o.size, out.cx, out.cy, out.size, ctrl_.vel_pan(), ctrl_.vel_tilt(), ctrl_.vel_depth(),
        t[0], t[1], t[2], t[3], cur_[0], cur_[1], cur_[2], cur_[3], out.publish ? 1 : 0, out.elbow_s);
      log_ << line;
    }
  }

  mr_crab::FollowController ctrl_;
  mr_crab::Joints cur_{};
  unsigned have_ = 0;
  bool was_limited_ = false;
  std::ofstream log_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr obs_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr traj_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<HandFollowController>());
  rclcpp::shutdown();
  return 0;
}
