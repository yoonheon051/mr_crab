#include "mr_crab_control/teleop_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace mr_crab
{

namespace
{
constexpr double kPi = 3.14159265358979323846;

double clamp(double v, double lo, double hi) {return std::min(std::max(v, lo), hi);}

double norm2(double x, double z) {return std::sqrt(x * x + z * z);}   // numpy.linalg.norm 과 같은 계산

/// 데드존 밖 초과분만 쓰고 ±1 로 제한 (hand_teleop.py 의 _dz)
double dz_map(double v, double dead)
{
  v = std::fabs(v) < dead ? 0.0 : v - std::copysign(dead, v);
  return clamp(v / (1.0 - dead), -1.0, 1.0);
}

bool in_range(double v, Range r) {return r.lo <= v && v <= r.hi;}
}  // namespace

IkResult solve_ik(Vec2 target, double q2, double q3, int iters)
{
  const double e = 1e-6, lam = 0.01;
  for (int it = 0; it < iters; ++it) {
    const Vec2 p = fk(q2, q3, 0.0).p4;
    const double ex = target.x - p.x, ez = target.z - p.z;
    if (norm2(ex, ez) < 1e-4) {return {q2, q3, true};}
    const Vec2 a = fk(q2 + e, q3, 0.0).p4, b = fk(q2, q3 + e, 0.0).p4;
    const double j00 = (a.x - p.x) / e, j01 = (b.x - p.x) / e;
    const double j10 = (a.z - p.z) / e, j11 = (b.z - p.z) / e;
    // dq = Jᵀ (J Jᵀ + λ² I)⁻¹ err
    const double l2 = lam * lam;
    const double m00 = j00 * j00 + j01 * j01 + l2;
    const double m01 = j00 * j10 + j01 * j11;
    const double m11 = j10 * j10 + j11 * j11 + l2;
    const double det = m00 * m11 - m01 * m01;
    const double y0 = (m11 * ex - m01 * ez) / det;
    const double y1 = (-m01 * ex + m00 * ez) / det;
    q2 += j00 * y0 + j10 * y1;
    q3 += j01 * y0 + j11 * y1;
  }
  const Vec2 p = fk(q2, q3, 0.0).p4;
  return {q2, q3, norm2(target.x - p.x, target.z - p.z) < 1e-3};
}

TeleopController::TeleopController(const TeleopParams & p)
: p_(p), fx_(p.smooth, p.smooth_beta), fy_(p.smooth, p.smooth_beta), gate_(p.pub_rate, p.pub_eps)
{
}

void TeleopController::set_pose(const Joints & q0)
{
  q0_ = q0;
  phi0_ = q0[1] + q0[2] + q0[3];       // 유지할 그리퍼 피치
  p4_0_ = fk(q0[1], q0[2], q0[3]).p4;  // 손이 가운데일 때의 joint4 위치
  has_pose_ = true;
}

bool TeleopController::try_dz(double d, Joints & cand, bool check_elbow) const
{
  const IkResult r = solve_ik({p4_0_.x + 0.0, p4_0_.z + d}, target_[1], target_[2]);
  cand = {0.0, r.q2, r.q3, phi0_ - r.q2 - r.q3};
  if (!r.ok || !in_range(cand[1], kJoint2) || !in_range(cand[2], kJoint3) || !in_range(cand[3], kJoint4)) {
    return false;
  }
  const PlanarPose pp = fk(cand[1], cand[2], cand[3]);
  if (std::min(pp.p4.z, pp.tip.z) < p_.min_height) {return false;}
  if (check_elbow && p_.avoid_elbow && elbow_index(cand[2]) < p_.elbow_stop) {return false;}
  return true;
}

void TeleopController::map_step(double cx, double cy, double dt, const Joints & cur, Output & out)
{
  const double ex = dz_map((cx - p_.neutral_x) / 0.5, p_.deadzone);   // +: 손이 화면 오른쪽
  const double ey = dz_map((p_.neutral_y - cy) / 0.5, p_.deadzone);   // +: 손이 위쪽
  // 좌우: joint1 (절대 대응)
  double j1 = q0_[0] + p_.pan_sign * ex * p_.yaw_range;
  j1 = std::min(std::max(j1, q0_[0] - p_.pan_range), q0_[0] + p_.pan_range);
  // 상하: joint4 위치 높이 + 피치 유지. 한계/최소 높이/특이점을 넘으면 그 범위 안에서 가장 큰 값을 쓴다
  const double dz = p_.z_sign * ey * p_.z_range;
  Joints sol{}, c{};
  bool have = try_dz(dz, sol);
  double used = dz;
  if (!have) {   // 이분 탐색 (한계에서 값이 계단식으로 튀지 않게)
    double lo = 0.0, hi = 1.0;
    have = try_dz(0.0, sol);
    for (int i = 0; i < 8; ++i) {
      const double mid = (lo + hi) / 2;
      if (try_dz(dz * mid, c)) {
        lo = mid;
        sol = c;
        have = true;
      } else {
        hi = mid;
      }
    }
    used = dz * lo;
    // 특이점 때문에 줄었는지 (안내용): 바로 다음 높이가 특이점 검사 없이는 풀린다면 특이점 탓
    if (p_.avoid_elbow && std::fabs(used - dz) >= 1e-6) {
      out.elbow_limited = try_dz(dz * std::min(1.0, lo + 1.0 / 256), c, false);
    }
  }
  if (!have) {   // 풀 수 없으면 그대로
    sol = target_;
  }
  sol[0] = j1;
  // 속도 제한: 모든 관절을 같은 비율로 줄여 동시에 도착 (관절별로 따로 자르면 j2+j3+j4 피치가 이동 중 틀어짐)
  const double vmax = p_.max_speed, lead = p_.max_speed * 0.6;
  double steps[4], big = 0;
  for (int j = 0; j < 4; ++j) {
    steps[j] = sol[j] - target_[j];
    big = std::max(big, std::fabs(steps[j]));
  }
  const double k = big <= vmax * dt ? 1.0 : vmax * dt / big;
  for (int j = 0; j < 4; ++j) {   // + 안티 와인드업 (실제 자세에서 너무 앞서가지 않게)
    target_[j] = std::min(std::max(target_[j] + k * steps[j], cur[j] - lead), cur[j] + lead);
  }
  char buf[96];
  std::snprintf(buf, sizeof(buf), "yaw %+.0f° z %+.1fcm%s", (j1 - q0_[0]) * (180.0 / kPi), used * 100,
    std::fabs(used - dz) < 1e-6 ? "" : (out.elbow_limited ? " (한계: 특이점)" : " (한계)"));
  note_ = buf;
}

Output TeleopController::step(const Observation & obs, const Joints * cur)
{
  Output out;
  const bool absent = obs.flags & kAbsent;
  if (obs.has_pose && (!has_pose_ || obs.pose != q0_)) {set_pose(obs.pose);}

  // Python 쪽 이벤트 (정지 제스처 시작 / 자세 이동 끝) — FollowController 와 같음
  if ((obs.flags & kStop) && cur && has_target_) {
    target_ = *cur;
    gate_.invalidate();
  }
  if ((obs.flags & kResync) && cur) {
    target_ = *cur;
    has_target_ = true;
    gate_.mark_sent(target_);
  }

  if (absent) {   // 다시 보인 손은 필터를 처음부터
    fx_.reset();
    fy_.reset();
  }
  if (p_.smooth > 0) {
    out.cx = fx_(obs.x, obs.t);
    out.cy = fy_(obs.y, obs.t);
  } else {
    out.cx = obs.x;
    out.cy = obs.y;
  }
  out.size = obs.size;

  if (obs.flags & kPaused) {   // 기준 자세로 이동 중에는 목표/명령을 건드리지 않는다
    out.ok = true;
    if (has_target_) {out.elbow_s = elbow_index(target_[2]);}
    return out;
  }
  // 처음/다시 보일 때 현재 자세에서 시작해 매핑된 자세로 부드럽게 이동
  if (!has_target_ || absent) {
    if (!cur) {return out;}
    target_ = *cur;
    has_target_ = true;
  }
  if (!cur || !has_pose_) {return out;}
  out.ok = true;
  if (!(obs.flags & kHold)) {map_step(out.cx, out.cy, obs.dt, *cur, out);}
  out.publish = gate_.should_publish(obs.t, target_);
  out.target = target_;
  out.elbow_s = elbow_index(target_[2]);
  return out;
}

}  // namespace mr_crab
