// hand_teleop_controller: 손 따라 움직이기(카메라 고정)의 제어 부분 (C++). 인식·제스처는 hand_teleop.py --cpp 가 맡는다.
//
//   hand_teleop.py --cpp ── /hand_teleop/observation (Float64MultiArray) ──▶ 이 노드 ── /arm_controller/joint_trajectory ──▶ 팔
//                        ◀── /hand_teleop/controller_state (String: "yaw … z …") ──
//   /joint_states ──▶ 이 노드
//
// observation.data = [t, dt, x, y, size, flags, q0_1, q0_2, q0_3, q0_4(, dist)]
//   q0 = 손이 가운데일 때의 기준 자세 (hand_teleop.py 의 --pose-file). Python 이 매번 실어 보내 검지 제스처의 목표와 늘 같다.
//   dist = 손까지의 거리 (m, 못 쟀으면 0). hand_teleop.py --depth 일 때만 오고, 그때만 앞뒤로 움직인다.
// 매개변수는 hand_teleop.py 의 명령행 옵션과 같은 이름(-는 _)·기본값이고, 팔꿈치 특이점 한계(avoid_elbow, elbow_stop)가 더 있다.
#include <cstdio>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include "mr_crab_control/ros_common.hpp"
#include "mr_crab_control/teleop_core.hpp"

class HandTeleopController : public rclcpp::Node
{
public:
  HandTeleopController()
  : Node("hand_teleop_controller"), ctrl_(read_params())
  {
    obs_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      "/hand_teleop/observation", 10, [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr m) {on_obs(*m);});
    js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10, [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {joints_.update(*m);});
    traj_pub_ = create_publisher<trajectory_msgs::msg::JointTrajectory>("/arm_controller/joint_trajectory", 10);
    state_pub_ = create_publisher<std_msgs::msg::String>("/hand_teleop/controller_state", 10);

    const std::string log_path = declare_parameter<std::string>("log", "");
    if (!log_path.empty()) {
      log_.open(log_path);
      log_ << "t,raw_x,raw_y,raw_size,x,y,size,vel_pan,vel_tilt,vel_depth,t_j1,t_j2,t_j3,t_j4,"
        "c_j1,c_j2,c_j3,c_j4,published,elbow_s,dist,reach\n";
    }
    const auto & p = ctrl_.params();
    RCLCPP_INFO(get_logger(), "시작. 팔꿈치 특이점 한계 %s (경계 %.2f)", p.avoid_elbow ? "켬" : "끔", p.elbow_stop);
  }

private:
  mr_crab::TeleopParams read_params()
  {
    mr_crab::TeleopParams p;
    p.neutral_x = declare_parameter("neutral_x", p.neutral_x);
    p.neutral_y = declare_parameter("neutral_y", p.neutral_y);
    p.deadzone = declare_parameter("deadzone", p.deadzone);
    p.yaw_range = declare_parameter("yaw_range", p.yaw_range);
    p.pan_range = declare_parameter("pan_range", p.pan_range);
    p.pan_sign = declare_parameter("pan_sign", p.pan_sign);
    p.z_range = declare_parameter("z_range", p.z_range);
    p.z_sign = declare_parameter("z_sign", p.z_sign);
    p.neutral_dist = declare_parameter("neutral_dist", p.neutral_dist);
    p.dist_range = declare_parameter("dist_range", p.dist_range);
    p.x_range = declare_parameter("x_range", p.x_range);
    p.x_sign = declare_parameter("x_sign", p.x_sign);
    if (!(p.dist_range > 0)) {throw std::invalid_argument("dist_range 는 0보다 커야 합니다");}
    p.min_height = declare_parameter("min_height", p.min_height);
    p.max_speed = declare_parameter("max_speed", p.max_speed);
    p.smooth = declare_parameter("smooth", p.smooth);
    p.smooth_beta = declare_parameter("smooth_beta", p.smooth_beta);
    p.pub_rate = declare_parameter("pub_rate", p.pub_rate);
    p.pub_eps = declare_parameter("pub_eps", p.pub_eps);
    p.horizon = declare_parameter("horizon", p.horizon);
    p.avoid_elbow = declare_parameter("avoid_elbow", p.avoid_elbow);
    p.elbow_stop = declare_parameter("elbow_stop", p.elbow_stop);
    return p;
  }

  void on_obs(const std_msgs::msg::Float64MultiArray & m)
  {
    mr_crab::Observation o;
    if (!mr_crab::parse_observation(m, o)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "observation 길이가 6보다 짧습니다 (%zu)", m.data.size());
      return;
    }
    if (!o.has_pose) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "observation 에 기준 자세가 없습니다 (hand_teleop.py --cpp 로 실행했나요?)");
    }
    const mr_crab::Output out = ctrl_.step(o, joints_.get());
    if (!out.ok) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "/joint_states 를 기다리는 중");
      return;
    }
    if (out.ref_just_set) {
      RCLCPP_INFO(get_logger(), "기준 거리 %.2f m 로 고정. 손이 이보다 멀어지거나 가까워지면 앞뒤로 움직입니다.", ctrl_.neutral_dist());
    }
    if (out.elbow_limited && !was_limited_) {
      RCLCPP_INFO(get_logger(), "팔꿈치 특이점 앞 (지표 %.3f) — 여기까지만 움직입니다.", out.elbow_s);
    }
    was_limited_ = out.elbow_limited;

    if (out.publish && !(o.flags & mr_crab::kDryRun)) {
      traj_pub_->publish(mr_crab::make_trajectory(out.target, ctrl_.params().horizon));
    }
    std_msgs::msg::String st;
    st.data = ctrl_.note();
    if (ctrl_.params().avoid_elbow) {
      char buf[32];
      std::snprintf(buf, sizeof(buf), " elbow=%.2f", out.elbow_s);
      st.data += buf;
    }
    state_pub_->publish(st);

    if (log_.is_open()) {
      const auto & t = ctrl_.target();
      const mr_crab::Joints & cur = joints_.q;
      char line[512];
      std::snprintf(line, sizeof(line),
        "%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,0.00000,0.00000,0.00000,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%d,%.5f,%.5f,%.5f\n",
        o.t, o.x, o.y, o.size, out.cx, out.cy, out.size, t[0], t[1], t[2], t[3], cur[0], cur[1], cur[2], cur[3],
        out.publish ? 1 : 0, out.elbow_s, o.dist, ctrl_.reach());
      log_ << line;
    }
  }

  mr_crab::TeleopController ctrl_;
  mr_crab::JointCache joints_;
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
  rclcpp::spin(std::make_shared<HandTeleopController>());
  rclcpp::shutdown();
  return 0;
}
