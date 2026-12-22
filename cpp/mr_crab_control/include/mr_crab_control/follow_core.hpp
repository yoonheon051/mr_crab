// 손 따라가기 제어 — ROS 와 무관한 순수 계산. hand_follow.py 의 control() / drive() / depth_step() / maybe_publish() 를
// 그대로 옮기고, 앞뒤 이동에 팔꿈치 특이점 감속을 더했다.
//
// 한 관측(카메라 프레임 하나)마다 step() 을 부른다:
//   1. 이벤트 처리: stop (정지 제스처 → 지금 자세로 바로 멈춤), resync (자세 이동 끝 → 지금 자세에서 다시 시작)
//   2. 손 위치·크기 One Euro 필터
//   3. paused(자세 이동 중) 이면 여기서 끝 (진행 중인 이동을 덮어쓰지 않음)
//   4. 손을 처음 봤거나 놓쳤다 다시 봤으면 목표 = 현재 자세
//   5. hold 가 아니면: 좌우(joint1)·상하(joint4) 비례제어, 앞뒤 이동(joint2·3·4)
//   6. 목표가 바뀌었을 때만 전송
//
// 팔꿈치 특이점 감속 (singularity_analysis 의 velocity damper 와 같은 식. 출처: https://github.com/yoonheon051/singularity_analysis
//   의 singularity_avoidance_controller. 6축 M0609 용을 4축 OMX 앞뒤 이동 1자유도에 맞게 옮김):
//   ṡ = ∂s/∂q3 · dq3/dt ≥ b(s)
//   b(s) = −k (s − stop)(influence − stop) / (influence − s)   stop < s < influence
//   b(s) = escape_gain (stop − s)                               s ≤ stop
//   앞뒤 이동은 1자유도(시선 방향 속도 v)라 q̇ = u·v (u = 1 m 당 관절 변화). 따라서 ṡ = (∂s/∂q3 · u3) v 이고,
//   조건을 지키지 못하면 v 만 줄인다. 좌우·상하(joint1·4)는 지표에 영향이 없어 건드리지 않는다.
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "mr_crab_control/omx_planar.hpp"

namespace mr_crab
{


/// One Euro 필터: 가만히 있을 땐 강하게 평활(떨림 제거), 빠르게 움직일 땐 약하게(지연 최소화)
class OneEuro
{
public:
  OneEuro(double min_cutoff = 1.0, double beta = 0.0, double d_cutoff = 1.0);
  void reset();
  double operator()(double x, double t);

private:
  static double alpha(double dt, double fc);
  double min_cutoff_, beta_, d_cutoff_;
  bool init_ = false;
  double x_ = 0, dx_ = 0, t_ = 0;
};

/// cur 를 want 쪽으로 최대 max_delta 만큼만 이동 (가속도 제한용)
double slew(double cur, double want, double max_delta);

/// 감속 하한 b(s). 영향 구간 밖이면 -inf (singularity_avoidance_controller 의 damper_bound 와 같음)
double damper_bound(double s, double stop, double influence, double gain, double escape_gain);

/// 목표가 실제로 바뀌었을 때만 보낸다 (hand_follow.py 의 maybe_publish). 같은 목표를 계속 다시 보내면 컨트롤러가 매번
/// 측정값(잡음 포함)에서 궤적을 다시 계산해 제자리에서 떨 수 있다. 안 보내면 컨트롤러는 마지막 목표 자세를 유지한다.
class PublishGate
{
public:
  PublishGate(double rate, double eps) : rate_(rate), eps_(eps) {}
  /// 보낼 차례면 target 을 보낸 것으로 기록하고 true
  bool should_publish(double now, const Joints & target);
  void invalidate() {has_sent_ = false;}                                    // 다음에 바로 보내게
  void mark_sent(const Joints & t) {sent_ = t; has_sent_ = true;}   // 이미 보낸 것으로 (다시 보내지 않게)
  int count() const {return n_pub_;}

private:
  double rate_, eps_;
  bool has_sent_ = false;
  Joints sent_{};
  double last_pub_ = -1e9;
  int n_pub_ = 0;
};

/// hand_follow.py 의 명령행 옵션과 같은 이름·기본값. 마지막 묶음이 특이점 감속
struct Params
{
  int pan_joint = 0;            // 0~3 = joint1~joint4
  int tilt_joint = 3;
  double pan_sign = -1.0;
  double tilt_sign = 1.0;
  double gain = 0.8;
  double max_rate = 0.4;
  double deadband = 0.06;
  double pan_range = 1.5;
  double tilt_min = -1.0;
  double tilt_max = 1.5;
  bool depth = true;            // false = --no-depth
  double depth_sign = 1.0;
  double depth_gain = 0.3;
  double max_depth_speed = 0.06;
  double depth_deadband = 0.18;
  double ref_size = 0.0;        // 0 이하 = 시작할 때 손 크기로 정함
  double min_height = 0.05;
  double max_travel = 0.12;
  double smooth = 1.0;          // 0 = 필터 끔
  double smooth_beta = 4.0;
  double accel = 1.5;
  double depth_accel = 0.3;
  double pub_rate = 30.0;
  double pub_eps = 0.001;
  double horizon = 0.05;
  // 팔꿈치 특이점 감속
  bool avoid_elbow = true;
  double elbow_stop = 0.10;     // 이 지표 아래로는 들어가지 않음 (singularity_analysis ELBOW_LIMIT, sin 5.7°)
  double influence_factor = 3.0;   // stop × 이 값부터 감속
  double damper_gain = 2.0;     // 1/s
  double escape_gain = 0.0;     // 1/s. 0 이면 경계 안쪽에서 스스로 벗어나지 않음 (더 들어가지만 않음)
};

/// Python(hand_follow.py --cpp) → 이 노드로 오는 관측의 flags 비트
enum ObsFlag : std::uint32_t
{
  kAbsent = 1u << 0,   // 손을 놓쳤다가 다시 봄 (필터·목표 다시 시작)
  kHold = 1u << 1,     // 정지 제스처 또는 자세 도착 후 대기: 목표를 움직이지 않음
  kPaused = 1u << 2,   // Python 이 자세 이동 중: 목표를 건드리거나 보내지 않음
  kResync = 1u << 3,   // 자세 이동이 끝남: 목표 = 현재 자세, 보내지 않음
  kStop = 1u << 4,     // 정지 제스처 시작: 목표 = 현재 자세, 바로 보냄
  kDryRun = 1u << 5,   // 계산만 하고 로봇에는 보내지 않음
};

struct Observation
{
  double t = 0;      // Python time.monotonic() (s)
  double dt = 0;     // 이전 프레임과의 간격 (Python 이 계산, 최대 0.2 s)
  double x = 0.5;    // 손바닥 중심 (정규화 화면 좌표 0~1)
  double y = 0.5;
  double size = 0;   // 손 크기 (손바닥 대각선 / 화면 높이)
  std::uint32_t flags = 0;
  bool has_pose = false;   // hand_teleop: 손이 가운데일 때의 기준 자세 (Python 의 --pose-file, 관측 data[6:10])
  Joints pose{};
  bool has_dist = false;   // hand_teleop --depth: 깊이 카메라를 쓰는 중 (관측 data[10] 이 있음)
  double dist = 0;         // 손까지의 거리 (m). 이번 프레임에 못 쟀으면 0
};

struct Output
{
  bool ok = false;           // false: /joint_states 를 아직 못 받음
  bool publish = false;      // 이번에 목표를 보낼 차례 (dry-run 이어도 true 일 수 있음)
  Joints target{};           // publish 일 때 보낼 관절 목표
  double cx = 0.5, cy = 0.5, size = 0;   // 필터된 손 위치·크기
  double elbow_s = 1.0;      // 목표 자세의 팔꿈치 지표
  bool elbow_limited = false;   // 이번 걸음에 특이점 감속이 앞뒤 속도를 줄였거나 막음
  bool ref_just_set = false;    // 이번에 기준 손 크기(hand_teleop 은 기준 거리)가 정해짐
};

class FollowController
{
public:
  explicit FollowController(const Params & p);

  /// cur: /joint_states 의 joint1~4. 아직 못 받았으면 nullptr
  Output step(const Observation & obs, const Joints * cur);

  const Params & params() const {return p_;}
  bool has_target() const {return has_target_;}
  const Joints & target() const {return target_;}
  double ref_size() const {return ref_;}
  double vel_pan() const {return vel_pan_;}
  double vel_tilt() const {return vel_tilt_;}
  double vel_depth() const {return vel_depth_;}
  double depth_pos() const {return depth_pos_;}
  const std::string & note() const {return note_;}   // 앞뒤 이동 상태 ("fwd +3.0cm/s", "limit: …")
  int publish_count() const {return gate_.count();}

private:
  void drive(double cx, double cy, double dt, const Joints & cur);
  void depth_step(double size, double dt, const Joints & cur, Output & out);
  void zero_velocity();

  Params p_;
  OneEuro fx_, fy_, fs_;
  bool has_target_ = false;
  Joints target_{};
  PublishGate gate_;
  double vel_pan_ = 0, vel_tilt_ = 0, vel_depth_ = 0;
  double ref_ = 0;               // 0 이하 = 아직 안 정함
  std::vector<double> ref_buf_;
  double depth_pos_ = 0;
  std::string note_;
};

}  // namespace mr_crab
