// RC-100 조종기로 팔 움직이기 — ROS 와 무관한 순수 계산 (표준 라이브러리만 사용)
//
// RC-100 (ROBOTIS) 은 BT-410 블루투스로 버튼 상태를 6바이트 패킷으로 보낸다. 받는 쪽 BT-410 을 USB-시리얼 어댑터(U2D2 의
// UART 포트 등)에 꽂으면 PC 에서는 57600 bps 시리얼 포트(/dev/ttyUSB*)로 보인다.
//   패킷: 0xFF 0x55 하위 ~하위 상위 ~상위   (~ = 비트 반전. 둘이 안 맞으면 버린다)
//   값:   버튼마다 한 비트. 동시에 누르면 더해진다 (Rc100Button)
//
// 조그(jog): 버튼을 누르고 있는 동안 목표 자세를 일정 속도로 옮긴다.
//   ←/→ : joint1 (좌우 회전)
//   ↑/↓ : joint4 위치 높이 (위/아래)          ┐ joint2·3 은 평면 역기구학(teleop_core 의 solve_ik),
//   1/3 : joint4 위치 앞/뒤                  ┘ joint4 는 그리퍼 피치(q2+q3+q4)를 유지
//   2   : 정지 (목표 = 지금 자세)
//   4   : 시작 자세 (ready.json, bringup 이 켜질 때 가는 자세). 접힌 홈 자세(home.json)는 안전 범위 밖이라
//         거기서는 조그가 막히므로 일부러 쓰지 않는다
//   5/6 : 그리퍼 열기/닫기
// 안전: 관절 한계(omx_planar 의 kJoint*), 최소 높이, 팔꿈치 특이점 지표(elbow_stop 아래로 더 들어가지 않음),
//       목표가 실제 자세보다 max_lead 이상 앞서가지 않음, 패킷이 timeout 동안 안 오면 손을 뗀 것으로 봄.
#pragma once

#include <cstdint>
#include <string>

#include "mr_crab_control/follow_core.hpp"
#include "mr_crab_control/omx_planar.hpp"

namespace mr_crab
{

enum Rc100Button : std::uint16_t
{
  kRcUp = 1u << 0,
  kRcDown = 1u << 1,
  kRcLeft = 1u << 2,
  kRcRight = 1u << 3,
  kRc1 = 1u << 4,
  kRc2 = 1u << 5,
  kRc3 = 1u << 6,
  kRc4 = 1u << 7,
  kRc5 = 1u << 8,
  kRc6 = 1u << 9,
};

/// 눌린 버튼 이름 ("U+L+1"). 없으면 "-"
std::string rc100_names(std::uint16_t buttons);

/// 바이트를 하나씩 넣으면 완성된 패킷의 버튼 값을 돌려준다. 깨진 바이트는 건너뛰고 다음 0xFF 0x55 를 찾는다
class Rc100Parser
{
public:
  /// 패킷이 완성되면 true 와 buttons. 아니면 false
  bool feed(std::uint8_t byte, std::uint16_t & buttons);
  int bad_packets() const {return bad_;}

private:
  std::uint8_t buf_[6]{};
  int n_ = 0;
  int bad_ = 0;
};

/// 버튼 값 → 6바이트 패킷 (시험·흉내용)
void rc100_encode(std::uint16_t buttons, std::uint8_t out[6]);

struct JogParams
{
  double yaw_speed = 0.5;      // rad/s, joint1
  double lin_speed = 0.04;     // m/s, joint4 위치 앞뒤·위아래
  double pan_min = -3.14;      // joint1 범위 (rad)
  double pan_max = 3.14;
  double pan_sign = 1.0;       // ← 을 누를 때 joint1 이 늘어나는 쪽(+1, 위에서 볼 때 반시계)인지
  double min_height = 0.05;    // joint4·끝점 최소 높이 (m)
  double max_lead = 0.15;      // rad. 목표가 실제 자세보다 이만큼 앞서면 더 밀지 않음
  double timeout = 0.3;        // s. 이 동안 패킷이 없으면 손을 뗀 것으로 봄
  double max_dt = 0.1;         // s. 한 걸음 최대 간격 (멈췄다 돌아와도 한 번에 크게 뛰지 않게)
  bool avoid_elbow = true;
  double elbow_stop = 0.10;    // singularity_analysis 의 ELBOW_LIMIT (teleop_core 와 같음)
  double pub_rate = 30.0;
  double pub_eps = 0.001;
};

/// 한 걸음의 결과. 조그 목표 외의 동작(홈·그리퍼)은 노드가 처리한다
struct JogOutput
{
  bool ok = false;             // false: /joint_states 를 아직 못 받음
  bool publish = false;        // 목표를 보낼 차례
  Joints target{};
  bool stop = false;           // 정지 버튼: 목표 = 지금 자세 (publish 도 true)
  bool ready = false;          // 시작 자세 버튼(4)을 막 누름
  int gripper = 0;             // +1 열기, -1 닫기 (막 누름), 0 없음
  bool limited = false;        // 한계 때문에 일부 축이 못 움직임
};

class JogController
{
public:
  explicit JogController(const JogParams & p);

  /// 패킷을 받을 때마다 (now: 초, 단조 시계)
  void on_buttons(std::uint16_t buttons, double now);
  /// 주기적으로 (cur: /joint_states 의 joint1~4, 아직 못 받았으면 nullptr)
  JogOutput step(double now, const Joints * cur);
  /// 다른 동작(자세 이동 등)이 끝난 뒤: 다음 조그는 지금 자세에서 시작
  void resync() {has_target_ = false; gate_.invalidate();}

  std::uint16_t buttons(double now) const;   // timeout 을 반영한 지금 눌린 버튼
  const std::string & note() const {return note_;}
  const JogParams & params() const {return p_;}

private:
  /// 평면(앞뒤 dx, 위아래 dz) 이동을 해 볼 때의 관절 해. 한계를 넘으면 false
  bool try_planar(const Joints & from, double dx, double dz, Joints & cand) const;

  JogParams p_;
  PublishGate gate_;
  std::uint16_t buttons_ = 0, prev_edge_ = 0;
  double last_packet_ = -1e9, last_step_ = -1;
  bool has_target_ = false;
  Joints target_{};
  std::string note_;
};

}  // namespace mr_crab
