// rc100_teleop: RC-100 조종기로 팔 움직이기. bringup 이 켜진 상태에서 실행 (./rc100_teleop.sh)
//
//   RC-100 ─(BT-410 블루투스)─▶ BT-410 + USB-시리얼 어댑터 = /dev/ttyUSB0 (57600 bps) ─▶ 이 노드
//   이 노드 ── /arm_controller/joint_trajectory ──▶ 팔      (조그·정지·시작 자세)
//           ── /gripper_controller/gripper_cmd (액션) ──▶ 그리퍼
//           ── /rc100/buttons (UInt16, 눌린 버튼 비트) · /rc100/state (String)
//   /joint_states ──▶ 이 노드
//
// 버튼 배치·안전 규칙은 rc100_core.hpp 머리말. 매개변수:
//   device (/dev/ttyUSB0), baud (57600), pose_file (ready.json 경로, 비우면 4번 버튼 끔), dry_run (false: 팔에 안 보냄),
//   rate (50 Hz), horizon (0.1 s), yaw_speed, lin_speed, pan_sign, min_height, max_lead, timeout, avoid_elbow, elbow_stop
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>
#include <map>
#include <memory>
#include <string>

#include <control_msgs/action/gripper_command.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int16.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include "mr_crab_control/go_home_core.hpp"
#include "mr_crab_control/rc100_core.hpp"
#include "mr_crab_control/ros_common.hpp"

using GripperCommand = control_msgs::action::GripperCommand;

namespace
{
constexpr double kGripOpen = 0.019, kGripClose = -0.006;   // hand_follow.py · dance.py 와 같은 값 (m)

speed_t baud_constant(int baud)
{
  switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    default: return 0;
  }
}

double mono_now()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

class Rc100Teleop : public rclcpp::Node
{
public:
  Rc100Teleop()
  : Node("rc100_teleop"), jog_(read_params())
  {
    device_ = declare_parameter<std::string>("device", "/dev/ttyUSB0");
    baud_ = declare_parameter<int>("baud", 57600);
    dry_run_ = declare_parameter<bool>("dry_run", false);
    horizon_ = declare_parameter<double>("horizon", 0.1);
    const double rate = declare_parameter<double>("rate", 50.0);
    const std::string pose_file = declare_parameter<std::string>("pose_file", "");
    if (!pose_file.empty()) {
      std::string err;
      if (mr_crab::load_pose_file(pose_file, pose_, err)) {
        RCLCPP_INFO(get_logger(), "시작 자세(4번 버튼): %s", pose_file.c_str());
      } else {
        RCLCPP_WARN(get_logger(), "자세 파일을 못 읽어 4번 버튼을 끕니다: %s", err.c_str());
      }
    }

    js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10, [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {on_joints(*m);});
    traj_pub_ = create_publisher<trajectory_msgs::msg::JointTrajectory>("/arm_controller/joint_trajectory", 10);
    buttons_pub_ = create_publisher<std_msgs::msg::UInt16>("/rc100/buttons", 10);
    state_pub_ = create_publisher<std_msgs::msg::String>("/rc100/state", 10);
    gripper_ = rclcpp_action::create_client<GripperCommand>(this, "/gripper_controller/gripper_cmd");

    open_serial();
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this] {tick();});
    const auto & p = jog_.params();
    RCLCPP_INFO(get_logger(), "시작. %s%s, 팔꿈치 특이점 한계 %s (경계 %.2f)", device_.c_str(),
      dry_run_ ? " (dry-run: 팔에 보내지 않음)" : "", p.avoid_elbow ? "켬" : "끔", p.elbow_stop);
  }

  ~Rc100Teleop() override
  {
    if (fd_ >= 0) {::close(fd_);}
  }

private:
  mr_crab::JogParams read_params()
  {
    mr_crab::JogParams p;
    p.yaw_speed = declare_parameter("yaw_speed", p.yaw_speed);
    p.lin_speed = declare_parameter("lin_speed", p.lin_speed);
    p.pan_min = declare_parameter("pan_min", p.pan_min);
    p.pan_max = declare_parameter("pan_max", p.pan_max);
    p.pan_sign = declare_parameter("pan_sign", p.pan_sign);
    p.min_height = declare_parameter("min_height", p.min_height);
    p.max_lead = declare_parameter("max_lead", p.max_lead);
    p.timeout = declare_parameter("timeout", p.timeout);
    p.avoid_elbow = declare_parameter("avoid_elbow", p.avoid_elbow);
    p.elbow_stop = declare_parameter("elbow_stop", p.elbow_stop);
    return p;
  }

  /// 시리얼 포트를 raw 8N1 로 연다. 실패하면 tick 이 1초마다 다시 시도 (어댑터를 나중에 꽂아도 됨)
  void open_serial()
  {
    last_open_try_ = mono_now();
    const speed_t speed = baud_constant(baud_);
    if (!speed) {
      RCLCPP_ERROR_ONCE(get_logger(), "지원하지 않는 baud: %d", baud_);
      return;
    }
    const int fd = ::open(device_.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s 를 열지 못했습니다 (%s). 어댑터 연결과 dialout 그룹을 확인하세요.",
        device_.c_str(), std::strerror(errno));
      return;
    }
    termios tio{};
    if (tcgetattr(fd, &tio) != 0) {
      ::close(fd);
      return;
    }
    cfmakeraw(&tio);
    cfsetispeed(&tio, speed);
    cfsetospeed(&tio, speed);
    tio.c_cflag |= CLOCAL | CREAD;
    tio.c_cflag &= ~(CSTOPB | CRTSCTS);
    tcsetattr(fd, TCSANOW, &tio);
    tcflush(fd, TCIFLUSH);
    fd_ = fd;
    RCLCPP_INFO(get_logger(), "%s 열림 (%d bps). 조종기 버튼을 눌러 보세요.", device_.c_str(), baud_);
  }

  void read_serial(double now)
  {
    if (fd_ < 0) {
      if (now - last_open_try_ > 1.0) {open_serial();}
      return;
    }
    std::uint8_t buf[256];
    while (true) {
      const ssize_t n = ::read(fd_, buf, sizeof(buf));
      if (n > 0) {
        for (ssize_t i = 0; i < n; ++i) {
          std::uint16_t b;
          if (parser_.feed(buf[i], b)) {on_packet(b, now);}
        }
        continue;
      }
      if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {return;}
      // n == 0 또는 오류: 어댑터가 빠짐
      RCLCPP_WARN(get_logger(), "%s 연결이 끊겼습니다. 다시 연결을 기다립니다.", device_.c_str());
      ::close(fd_);
      fd_ = -1;
      return;
    }
  }

  void on_packet(std::uint16_t b, double now)
  {
    jog_.on_buttons(b, now);
    if (b != last_logged_) {
      RCLCPP_INFO(get_logger(), "버튼: %s", mr_crab::rc100_names(b).c_str());
      last_logged_ = b;
    }
    std_msgs::msg::UInt16 m;
    m.data = b;
    buttons_pub_->publish(m);
  }

  void on_joints(const sensor_msgs::msg::JointState & m)
  {
    joints_.update(m);
    for (size_t i = 0; i < m.name.size() && i < m.position.size(); ++i) {state_[m.name[i]] = m.position[i];}
  }

  void tick()
  {
    const double now = mono_now();
    read_serial(now);
    // 손을 뗀 것으로 바뀌면(timeout) 기록에도 남긴다
    if (jog_.buttons(now) == 0 && last_logged_ != 0) {
      RCLCPP_INFO(get_logger(), "버튼: - (신호 없음)");
      last_logged_ = 0;
    }

    mr_crab::JogOutput out = jog_.step(now, joints_.get());
    if (out.gripper) {send_gripper(out.gripper > 0);}
    if (moving_until_ > now) {   // 자세 이동 중: 정지 버튼만 받는다
      if (out.stop) {
        moving_until_ = 0;
        send(out.target, horizon_);
        RCLCPP_INFO(get_logger(), "자세 이동 정지");
      }
      publish_state("자세 이동 중");
      return;
    }
    if (moving_until_ > 0) {   // 자세 이동 끝
      moving_until_ = 0;
      jog_.resync();
    }
    if (out.ready) {
      move_to_pose();
      return;
    }
    if (out.publish) {send(out.target, horizon_);}
    publish_state(jog_.note());
  }

  /// pose_file 자세로 이동 (go_home 과 같은 규칙으로 시간을 정함: 가장 많이 움직이는 관절이 0.35 rad/s)
  void move_to_pose()
  {
    if (pose_.empty()) {
      RCLCPP_WARN(get_logger(), "자세 파일이 없어 4번 버튼을 무시합니다 (pose_file 매개변수).");
      return;
    }
    if (!mr_crab::has_all_joints(pose_, state_)) {
      RCLCPP_WARN(get_logger(), "joint_states 를 아직 다 받지 못해 자세 이동을 건너뜁니다.");
      return;
    }
    const mr_crab::HomePlan plan = mr_crab::plan_home(pose_, state_);
    if (plan.already_home) {
      RCLCPP_INFO(get_logger(), "이미 시작 자세입니다.");
      return;
    }
    mr_crab::Joints target{};
    for (int j = 0; j < 4; ++j) {
      target[j] = state_.count(mr_crab::kArmJoints[j]) ? state_.at(mr_crab::kArmJoints[j]) : 0.0;
      for (const auto & kv : pose_) {
        if (kv.first == mr_crab::kArmJoints[j]) {target[j] = kv.second;}
      }
    }
    RCLCPP_INFO(get_logger(), "시작 자세로 이동 (%.1f초)", plan.duration);
    send(target, plan.duration);
    moving_until_ = mono_now() + plan.duration + 0.2;
  }

  void send(const mr_crab::Joints & target, double horizon)
  {
    if (dry_run_) {return;}
    traj_pub_->publish(mr_crab::make_trajectory(target, horizon));
  }

  void send_gripper(bool open)
  {
    RCLCPP_INFO(get_logger(), "그리퍼 %s", open ? "열기" : "닫기");
    if (dry_run_) {return;}
    if (!gripper_->action_server_is_ready()) {
      RCLCPP_WARN(get_logger(), "gripper_controller 액션 서버가 없습니다.");
      return;
    }
    GripperCommand::Goal g;
    g.command.position = open ? kGripOpen : kGripClose;
    g.command.max_effort = 0.0;
    gripper_->async_send_goal(g);
  }

  void publish_state(const std::string & note)
  {
    if (note == last_state_) {return;}
    last_state_ = note;
    std_msgs::msg::String m;
    m.data = note;
    state_pub_->publish(m);
  }

  mr_crab::JogController jog_;
  mr_crab::Rc100Parser parser_;
  mr_crab::JointCache joints_;
  std::map<std::string, double> state_;
  mr_crab::PoseList pose_;
  std::string device_;
  int baud_ = 57600;
  bool dry_run_ = false;
  double horizon_ = 0.1;
  int fd_ = -1;
  double last_open_try_ = 0;
  double moving_until_ = 0;
  std::uint16_t last_logged_ = 0;
  std::string last_state_;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr traj_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt16>::SharedPtr buttons_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp_action::Client<GripperCommand>::SharedPtr gripper_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Rc100Teleop>());
  rclcpp::shutdown();
  return 0;
}
