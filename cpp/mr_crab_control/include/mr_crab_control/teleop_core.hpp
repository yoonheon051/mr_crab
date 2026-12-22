// 손 따라 움직이기(카메라 고정) 제어 — ROS 와 무관한 순수 계산. hand_teleop.py 의 control() / map_step() / solve_ik() 를
// 그대로 옮겼다.
//
// 손의 화면 위치를 팔 자세에 바로 대응시킨다:
//   - 손이 가운데(neutral_x/y)면 기준 자세 q0 (Python 이 관측에 실어 보내는 --pose-file 자세)
//   - 좌우 → joint1 = q0₁ + pan_sign · ex · yaw_range  (q0₁ ± pan_range 안)
//   - 위아래 → joint4 위치를 dz = z_sign · ey · z_range 만큼 올리고 내림. joint2·3 은 평면 역기구학(감쇠 최소제곱 반복),
//     joint4 는 그리퍼 피치 φ0 = q0₂+q0₃+q0₄ 를 유지. 관절 한계·최소 높이를 넘으면 이분 탐색으로 가능한 가장 큰 dz 를 쓴다.
//   - 앞뒤 (--depth 일 때만) → joint4 위치를 dx = x_sign · ed · x_range 만큼 앞뒤로. ed 는 손까지의 거리가 기준 거리에서 벗어난 정도
//     (dist_range 면 ±1). 위에서 정한 높이는 그대로 두고, 그 높이에서 갈 수 있는 가장 큰 dx 를 같은 이분 탐색으로 고른다.
//     거리를 못 잰 프레임에는 마지막 거리를 그대로 쓴다.
//   - 모든 관절을 같은 비율로 줄여 max_speed 를 넘지 않게 하고(피치가 이동 중 틀어지지 않게), 실제 자세에서 너무 앞서가지 않게 자른다.
//
// 팔꿈치 특이점: 위치를 바로 대응시키는 방식이라 감속 대신, 팔꿈치 지표가 elbow_stop 보다 작은 IK 해를 관절 한계처럼 거른다.
// (지표와 경계값 0.10 은 https://github.com/yoonheon051/singularity_analysis 에서 가져옴)
// 그러면 이분 탐색이 경계 앞의 가장 큰 높이를 고른다. 기본 범위(±8 cm)에서는 지표가 0.63 아래로 내려가지 않고,
// 앞뒤(±6 cm)까지 써도 0.45 아래로 내려가지 않아 동작이 원본과 같다.
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "mr_crab_control/follow_core.hpp"
#include "mr_crab_control/omx_planar.hpp"

namespace mr_crab
{

/// hand_teleop.py 의 명령행 옵션과 같은 이름·기본값. 마지막 묶음이 특이점 한계
struct TeleopParams
{
  double neutral_x = 0.5;
  double neutral_y = 0.5;
  double deadzone = 0.05;
  double yaw_range = 0.8;
  double pan_range = 1.2;
  double pan_sign = -1.0;
  double z_range = 0.08;
  double z_sign = 1.0;
  double neutral_dist = 0.0;    // 손이 이 거리(m)면 앞뒤 기준 위치. 0 이하 = 시작할 때 잰 거리
  double dist_range = 0.15;     // 기준 거리에서 이만큼(m) 벗어나면 x_range 만큼 움직임
  double x_range = 0.06;
  double x_sign = 1.0;          // 1 = 손이 카메라에서 멀어지면 앞으로
  double min_height = 0.05;
  double max_speed = 0.5;
  double smooth = 1.5;
  double smooth_beta = 8.0;
  double pub_rate = 30.0;
  double pub_eps = 0.001;
  double horizon = 0.05;
  bool avoid_elbow = true;
  double elbow_stop = 0.10;
};

struct IkResult
{
  double q2, q3;
  bool ok;
};

/// joint4 위치를 target(x, z)에 놓는 (q2, q3). hand_teleop.py 의 solve_ik 와 같은 감쇠 최소제곱 반복
IkResult solve_ik(Vec2 target, double q2, double q3, int iters = 40);

class TeleopController
{
public:
  explicit TeleopController(const TeleopParams & p);

  /// cur: /joint_states 의 joint1~4. 아직 못 받았으면 nullptr. obs.has_pose 가 한 번은 와야 움직인다
  Output step(const Observation & obs, const Joints * cur);

  const TeleopParams & params() const {return p_;}
  bool has_target() const {return has_target_;}
  const Joints & target() const {return target_;}
  double neutral_dist() const {return neutral_dist_;}   // 0 이하 = 아직 안 정함
  double reach() const {return reach_;}                 // 지금 쓰는 앞(+)/뒤(-) 이동량 (m)
  const std::string & note() const {return note_;}   // "yaw +12° z +3.0cm (한계)", 깊이를 쓰면 뒤에 " x +2.0cm dist 0.61m"
  int publish_count() const {return gate_.count();}

private:
  void set_pose(const Joints & q0);
  /// 앞으로 dx, 위로 dz 옮겼을 때의 관절 해 (joint2~4). seed 에서 반복을 시작한다. 못 풀거나 한계를 넘으면 false.
  /// check_elbow=false 면 특이점 한계는 보지 않음
  bool solve_at(double dx, double dz, const Joints & seed, Joints & cand, bool check_elbow) const;
  /// 손까지의 거리 → 가고 싶은 앞뒤 이동량 (m). 기준 거리가 아직 없으면 먼저 정한다
  double want_reach(double dist, Output & out);
  void map_step(double cx, double cy, double dist, double dt, bool use_depth, const Joints & cur, Output & out);

  TeleopParams p_;
  OneEuro fx_, fy_, fd_;
  PublishGate gate_;
  bool has_pose_ = false;
  Joints q0_{};
  double phi0_ = 0;
  Vec2 p4_0_{0, 0};
  bool has_target_ = false;
  Joints target_{};
  double neutral_dist_;
  std::vector<double> dist_buf_;
  double dist_f_ = 0;            // 필터된 거리 (m). 0 = 아직 못 잼
  double reach_ = 0;
  std::string note_;
};

}  // namespace mr_crab
