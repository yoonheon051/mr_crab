#include "mr_crab_control/follow_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <numeric>

#include "mr_crab_control/omx_planar.hpp"

namespace mr_crab
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kHfov = 1.05;   // C270 대략적인 화각(rad). 화면 오차 → 각도 오차 환산용
constexpr double kVfov = 0.80;
constexpr double kLead2 = 0.35;  // 앞뒤 이동 중 목표가 실제 자세보다 앞서갈 수 있는 최대 관절 각도 차(rad)
constexpr int kRefFrames = 15;   // 기준 손 크기를 정할 때 평균하는 프레임 수

double clamp(double v, double lo, double hi) {return std::min(std::max(v, lo), hi);}

double deadband(double e, double band)
{
  return std::fabs(e) < band ? 0.0 : e - std::copysign(band, e);   // 데드밴드 밖 초과분만 사용
}
}  // namespace

// ── OneEuro ──
OneEuro::OneEuro(double min_cutoff, double beta, double d_cutoff)
: min_cutoff_(min_cutoff), beta_(beta), d_cutoff_(d_cutoff) {}

void OneEuro::reset() {init_ = false;}

double OneEuro::alpha(double dt, double fc)
{
  return 1.0 / (1.0 + 1.0 / (2.0 * kPi * fc) / dt);
}

double OneEuro::operator()(double x, double t)
{
  if (!init_) {
    init_ = true;
    x_ = x;
    dx_ = 0.0;
    t_ = t;
    return x;
  }
  const double dt = t - t_;
  if (dt <= 1e-6) {return x_;}
  t_ = t;
  const double dx = (x - x_) / dt;
  dx_ += alpha(dt, d_cutoff_) * (dx - dx_);
  const double fc = min_cutoff_ + beta_ * std::fabs(dx_);
  x_ += alpha(dt, fc) * (x - x_);
  return x_;
}

double slew(double cur, double want, double max_delta)
{
  return cur + clamp(want - cur, -max_delta, max_delta);
}

double damper_bound(double s, double stop, double influence, double gain, double escape_gain)
{
  if (s >= influence) {return -std::numeric_limits<double>::infinity();}
  if (s > stop) {return -gain * (s - stop) * (influence - stop) / (influence - s);}
  return escape_gain * (stop - s);
}

// ── FollowController ──
FollowController::FollowController(const Params & p)
: p_(p),
  fx_(p.smooth, p.smooth_beta),
  fy_(p.smooth, p.smooth_beta),
  // 손 크기(로그) 필터: 손목/손 기울임에 크기가 쉽게 ±20% 변하므로 훨씬 강하게
  fs_(p.smooth * 0.35, p.smooth_beta * 0.4),
  ref_(p.ref_size)
{
}

void FollowController::zero_velocity()
{
  vel_pan_ = vel_tilt_ = vel_depth_ = 0.0;
}

Output FollowController::step(const Observation & obs, const Joints * cur)
{
  Output out;
  const bool absent = obs.flags & kAbsent;
  const double now = obs.t;

  // 1. Python 쪽 이벤트 (정지 제스처 시작 / 자세 이동 끝)
  if ((obs.flags & kStop) && cur && has_target_) {
    target_ = *cur;        // 목표가 앞서 있던 만큼 되돌아가지 않게 지금 위치에서 멈춘다
    has_sent_ = false;     // 그 목표를 바로 보낸다
  }
  if ((obs.flags & kResync) && cur) {
    target_ = *cur;        // 도착한 자세에서 다시 시작
    has_target_ = true;
    sent_ = target_;
    has_sent_ = true;
    depth_pos_ = 0.0;
  }

  // 2. 필터 (다시 보인 손은 처음부터)
  if (absent) {
    fx_.reset();
    fy_.reset();
    fs_.reset();
    zero_velocity();
  }
  const double raw_size = std::max(obs.size, 1e-6);
  if (p_.smooth > 0) {
    out.cx = fx_(obs.x, now);
    out.cy = fy_(obs.y, now);
    out.size = std::exp(fs_(std::log(raw_size), now));
  } else {
    out.cx = obs.x;
    out.cy = obs.y;
    out.size = raw_size;
  }

  // 3. 자세 이동 중에는 목표를 건드리거나 보내지 않는다
  if (obs.flags & kPaused) {
    out.ok = true;
    if (has_target_) {out.elbow_s = elbow_index(target_[2]);}
    return out;
  }

  // 4. 처음이거나 손을 놓쳤다 다시 봤을 때: 지금 자세에서 다시 시작
  //    (그 사이 대시보드 등으로 팔이 움직였어도 옛 자세로 튀지 않게)
  if (!has_target_ || absent) {
    if (!cur) {return out;}
    target_ = *cur;
    has_target_ = true;
    depth_pos_ = 0.0;
  }
  if (!cur) {return out;}
  out.ok = true;

  // 5. 목표 갱신
  if (obs.flags & kHold) {
    zero_velocity();     // 필터는 계속 갱신(풀 때 튀지 않게)하지만 목표는 움직이지 않는다
  } else {
    drive(out.cx, out.cy, obs.dt, *cur);
    if (p_.depth) {depth_step(out.size, obs.dt, *cur, out);}
  }

  // 6. 전송
  out.publish = maybe_publish(now);
  out.target = target_;
  out.elbow_s = elbow_index(target_[2]);
  return out;
}

void FollowController::drive(double cx, double cy, double dt, const Joints & cur)
{
  const double ex = deadband(cx - 0.5, p_.deadband);
  const double ey = deadband(cy - 0.5, p_.deadband);
  const double lead = p_.max_rate * 0.6;   // 목표가 실제 위치보다 앞서갈 수 있는 최대 거리(rad)
  struct Axis {double * vel; int j; double e, fov, sign, lo, hi;};
  const Axis axes[2] = {
    {&vel_pan_, p_.pan_joint, ex, kHfov, p_.pan_sign, -p_.pan_range, p_.pan_range},
    {&vel_tilt_, p_.tilt_joint, ey, kVfov, p_.tilt_sign, p_.tilt_min, p_.tilt_max},
  };
  for (const Axis & a : axes) {
    const double c = cur[a.j];
    const double rate = clamp(a.sign * p_.gain * a.e * a.fov, -p_.max_rate, p_.max_rate);
    *a.vel = slew(*a.vel, rate, p_.accel * dt);   // 가속도 제한: 속도가 갑자기 바뀌지 않게
    double t = target_[a.j] + *a.vel * dt;
    t = clamp(t, c - lead, c + lead);             // 안티 와인드업: 팔이 못 따라가도 목표가 계속 달아나지 않게
    t = clamp(t, std::min(a.lo, c), std::max(a.hi, c));   // 이미 범위 밖이면 튀지 않고 안쪽으로만 돌아오게
    target_[a.j] = t;
  }
}

void FollowController::depth_step(double size, double dt, const Joints & cur, Output & out)
{
  char buf[96];
  if (ref_ <= 0) {   // 시작할 때 손 크기 15프레임 평균을 기준으로
    ref_buf_.push_back(size);
    if (static_cast<int>(ref_buf_.size()) >= kRefFrames) {
      ref_ = std::accumulate(ref_buf_.begin(), ref_buf_.end(), 0.0) / ref_buf_.size();
      out.ref_just_set = true;
    }
    note_ = "calibrating";
    return;
  }
  double e = (ref_ - size) / ref_;   // + : 기준보다 작음(멀다) → 다가가기
  e = deadband(e, p_.depth_deadband);
  double v = clamp(p_.depth_sign * p_.depth_gain * e, -p_.max_depth_speed, p_.max_depth_speed);
  v = vel_depth_ = slew(vel_depth_, v, p_.depth_accel * dt);
  if (std::fabs(v) < 1e-4) {
    vel_depth_ = 0.0;
    note_ = "hold";
    return;
  }

  Joints & t = target_;
  const double s_now = elbow_index(t[2]);

  // 팔꿈치 특이점 감속: ṡ = (∂s/∂q3 · u3) v ≥ b(s) 가 되도록 v 만 줄인다
  if (p_.avoid_elbow && s_now < p_.elbow_stop * p_.influence_factor) {
    const double u3 = depth_dq(t[1], t[2], t[3], 1.0)[1];   // 1 m 당 q3 변화
    const double rate_per_v = elbow_index_dq3(t[2]) * u3;    // v = 1 m/s 일 때 ṡ
    const double b = damper_bound(s_now, p_.elbow_stop, p_.elbow_stop * p_.influence_factor,
      p_.damper_gain, p_.escape_gain);
    if (rate_per_v * v < b) {
      v = std::fabs(rate_per_v) > 1e-9 ? b / rate_per_v : 0.0;
      v = clamp(v, -p_.max_depth_speed, p_.max_depth_speed);
      vel_depth_ = v;
      out.elbow_limited = true;
      if (std::fabs(v) < 1e-4) {
        vel_depth_ = 0.0;
        std::snprintf(buf, sizeof(buf), "limit: 특이점(팔꿈치) s=%.2f", s_now);
        note_ = buf;
        return;
      }
    }
  }

  const double dist = v * dt;
  const auto d = depth_dq(t[1], t[2], t[3], dist);
  const Joints cand{t[0], t[1] + d[0], t[2] + d[1], t[3] + d[2]};
  const char * why = nullptr;
  const Range lim[3] = {kJoint2, kJoint3,
    {std::max(kJoint4.lo, p_.tilt_min), std::min(kJoint4.hi, p_.tilt_max)}};
  for (int k = 0; k < 3; ++k) {
    const int j = k + 1;
    if (!(std::min(lim[k].lo, t[j]) <= cand[j] && cand[j] <= std::max(lim[k].hi, t[j]))) {
      why = (j == 1) ? "joint2 한계" : (j == 2) ? "joint3 한계" : "joint4 한계";
    } else if (std::fabs(cand[j] - cur[j]) > kLead2 && std::fabs(cand[j] - cur[j]) > std::fabs(t[j] - cur[j])) {
      why = "팔이 아직 못 따라옴";
    }
  }
  const PlanarPose pc = fk(cand[1], cand[2], cand[3]);
  const PlanarPose p0 = fk(t[1], t[2], t[3]);
  const double hc = std::min(pc.p4.z, pc.tip.z), h0 = std::min(p0.p4.z, p0.tip.z);
  if (hc < p_.min_height && hc < h0) {why = "최소 높이";}
  if (std::fabs(depth_pos_ + dist) > p_.max_travel && std::fabs(depth_pos_ + dist) > std::fabs(depth_pos_)) {
    why = "최대 이동 거리";
  }
  // 이산 시간에서 감속 식이 경계를 살짝 넘길 수 있으므로 한 번 더 막는다
  const double s_cand = elbow_index(cand[2]);
  if (p_.avoid_elbow && s_cand < p_.elbow_stop && s_cand < s_now) {
    why = "특이점(팔꿈치)";
    out.elbow_limited = true;
  }
  if (why) {
    std::snprintf(buf, sizeof(buf), "limit: %s", why);
    note_ = buf;
    return;
  }
  target_ = cand;
  depth_pos_ += dist;
  std::snprintf(buf, sizeof(buf), "%s %+.1fcm/s%s", v > 0 ? "fwd" : "back", v * 100,
    out.elbow_limited ? " (특이점 감속)" : "");
  note_ = buf;
}

bool FollowController::maybe_publish(double now)
{
  // 목표가 실제로 바뀌었을 때만 보낸다. 같은 목표를 계속 다시 보내면 컨트롤러가 매번 측정값(잡음 포함)에서
  // 궤적을 다시 계산해 제자리에서 떨 수 있다. 안 보내면 컨트롤러는 마지막 목표 자세를 유지한다.
  if (now - last_pub_ < 1.0 / p_.pub_rate) {return false;}
  if (has_sent_) {
    double m = 0;
    for (int j = 0; j < 4; ++j) {m = std::max(m, std::fabs(target_[j] - sent_[j]));}
    if (m < p_.pub_eps) {return false;}
  }
  last_pub_ = now;
  sent_ = target_;
  has_sent_ = true;
  ++n_pub_;
  return true;
}

}  // namespace mr_crab
