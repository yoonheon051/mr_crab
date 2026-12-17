#include "mr_crab_control/rc100_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "mr_crab_control/teleop_core.hpp"

namespace mr_crab
{

namespace
{
bool in_range(double v, Range r) {return r.lo <= v && v <= r.hi;}
}  // namespace

std::string rc100_names(std::uint16_t b)
{
  static const char * const kNames[10] = {"U", "D", "L", "R", "1", "2", "3", "4", "5", "6"};
  std::string s;
  for (int i = 0; i < 10; ++i) {
    if (b & (1u << i)) {
      if (!s.empty()) {s += '+';}
      s += kNames[i];
    }
  }
  return s.empty() ? "-" : s;
}

bool Rc100Parser::feed(std::uint8_t byte, std::uint16_t & buttons)
{
  // 머리 두 바이트(0xFF 0x55)가 맞을 때까지는 버린다
  if (n_ == 0 && byte != 0xFF) {return false;}
  if (n_ == 1 && byte != 0x55) {
    n_ = byte == 0xFF ? 1 : 0;   // 0xFF 0xFF 0x55 처럼 와도 맞춘다
    return false;
  }
  buf_[n_++] = byte;
  if (n_ < 6) {return false;}
  n_ = 0;
  const std::uint8_t lo = buf_[2], hi = buf_[4];
  if (static_cast<std::uint8_t>(~lo) != buf_[3] || static_cast<std::uint8_t>(~hi) != buf_[5]) {
    ++bad_;
    return false;
  }
  buttons = static_cast<std::uint16_t>(lo | (hi << 8));
  return true;
}

void rc100_encode(std::uint16_t buttons, std::uint8_t out[6])
{
  const auto lo = static_cast<std::uint8_t>(buttons & 0xFF), hi = static_cast<std::uint8_t>(buttons >> 8);
  out[0] = 0xFF;
  out[1] = 0x55;
  out[2] = lo;
  out[3] = static_cast<std::uint8_t>(~lo);
  out[4] = hi;
  out[5] = static_cast<std::uint8_t>(~hi);
}

JogController::JogController(const JogParams & p)
: p_(p), gate_(p.pub_rate, p.pub_eps)
{
}

void JogController::on_buttons(std::uint16_t buttons, double now)
{
  buttons_ = buttons;
  last_packet_ = now;
}

std::uint16_t JogController::buttons(double now) const
{
  return now - last_packet_ <= p_.timeout ? buttons_ : 0;
}

bool JogController::try_planar(const Joints & from, double dx, double dz, Joints & cand) const
{
  const Vec2 p4 = fk(from[1], from[2], from[3]).p4;   // 지금 joint4 위치
  const double phi = from[1] + from[2] + from[3];   // 그리퍼 피치 유지
  const IkResult r = solve_ik({p4.x + dx, p4.z + dz}, from[1], from[2]);
  cand = {from[0], r.q2, r.q3, phi - r.q2 - r.q3};
  if (!r.ok || !in_range(cand[1], kJoint2) || !in_range(cand[2], kJoint3) || !in_range(cand[3], kJoint4)) {
    return false;
  }
  const PlanarPose pp = fk(cand[1], cand[2], cand[3]), pf = fk(from[1], from[2], from[3]);
  const double low = std::min(pp.p4.z, pp.tip.z), low_from = std::min(pf.p4.z, pf.tip.z);
  if (low < p_.min_height && low < low_from) {
    return false;   // 너무 낮은데 더 내려가려 함 (이미 낮을 때 올라가는 건 허용)
  }
  if (p_.avoid_elbow) {
    const double s = elbow_index(cand[2]);
    if (s < p_.elbow_stop && s < elbow_index(from[2])) {return false;}   // 특이점 쪽으로 더 들어가지 않음
  }
  return true;
}

JogOutput JogController::step(double now, const Joints * cur)
{
  JogOutput out;
  const double dt = last_step_ < 0 ? 0.0 : std::clamp(now - last_step_, 0.0, p_.max_dt);
  last_step_ = now;
  const std::uint16_t b = buttons(now);
  const std::uint16_t pressed = b & ~prev_edge_;   // 이번에 새로 눌린 버튼
  prev_edge_ = b;
  if (pressed & kRc4) {out.ready = true;}
  if (pressed & kRc5) {out.gripper = +1;}
  if (pressed & kRc6) {out.gripper = -1;}
  if (!cur) {
    note_ = "joint_states 기다리는 중";
    return out;
  }
  out.ok = true;

  if (b & kRc2) {   // 정지: 지금 자세에 멈추고 버튼을 놓을 때까지 조그 안 함
    target_ = *cur;
    has_target_ = true;
    if (pressed & kRc2) {
      out.stop = out.publish = true;
      out.target = target_;
      gate_.mark_sent(target_);
    }
    note_ = "정지";
    return out;
  }

  const int yaw = ((b & kRcLeft) ? 1 : 0) - ((b & kRcRight) ? 1 : 0);
  const int up = ((b & kRcUp) ? 1 : 0) - ((b & kRcDown) ? 1 : 0);
  const int fwd = ((b & kRc1) ? 1 : 0) - ((b & kRc3) ? 1 : 0);
  if (yaw == 0 && up == 0 && fwd == 0) {
    // 손을 떼면 마지막 목표에서 멈춘다 (목표는 실제 자세보다 조금만 앞서 있으므로 금방 도착). 다음 조그는 지금 자세에서
    has_target_ = false;
    note_ = "대기";
    return out;
  }
  if (!has_target_) {
    target_ = *cur;
    has_target_ = true;
    gate_.invalidate();
  }

  // 목표가 실제 자세보다 너무 앞서 있으면(팔이 못 따라오거나 막힘) 더 밀지 않는다
  double lead = 0;
  for (int j = 0; j < 4; ++j) {lead = std::max(lead, std::fabs(target_[j] - (*cur)[j]));}
  note_.clear();
  if (lead < p_.max_lead && dt > 0) {
    Joints next = target_;
    if (yaw) {
      const double j1 = next[0] + p_.pan_sign * yaw * p_.yaw_speed * dt;
      if (j1 < p_.pan_min || j1 > p_.pan_max) {
        out.limited = true;
      }
      next[0] = std::clamp(j1, p_.pan_min, p_.pan_max);
    }
    // 앞뒤와 위아래를 따로 해 본다 (한쪽이 한계여도 다른 쪽은 움직이게)
    const double step = p_.lin_speed * dt;
    Joints cand;
    if (fwd) {
      if (try_planar(next, fwd * step, 0.0, cand)) {next = cand;} else {out.limited = true;}
    }
    if (up) {
      if (try_planar(next, 0.0, up * step, cand)) {next = cand;} else {out.limited = true;}
    }
    target_ = next;
  } else if (lead >= p_.max_lead) {
    note_ = "팔이 따라오길 기다림 ";
  }

  const PlanarPose pp = fk(target_[1], target_[2], target_[3]);
  const bool outside = !in_range(target_[1], kJoint2) || !in_range(target_[2], kJoint3) || !in_range(target_[3], kJoint4);
  const char * why = !out.limited ? "" : outside ? " (안전 범위 밖: 4번으로 시작 자세)" : " (한계)";
  char buf[128];
  std::snprintf(buf, sizeof(buf), "%sj1 %+.0f° x %.1fcm z %.1fcm%s", note_.c_str(), target_[0] * 57.29577951308232,
    pp.p4.x * 100, pp.p4.z * 100, why);
  note_ = buf;

  if (gate_.should_publish(now, target_)) {
    out.publish = true;
    out.target = target_;
  }
  return out;
}

}  // namespace mr_crab
