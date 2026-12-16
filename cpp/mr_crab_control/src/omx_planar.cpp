#include "mr_crab_control/omx_planar.hpp"

#include <cmath>

namespace mr_crab
{

Vec2 rot(double th, Vec2 v)
{
  const double c = std::cos(th), s = std::sin(th);
  return {v.x * c + v.z * s, -v.x * s + v.z * c};
}

PlanarPose fk(double q2, double q3, double q4)
{
  const Vec2 a = rot(q2, kLA), b = rot(q2 + q3, kLB), c = rot(q2 + q3 + q4, kLC);
  const Vec2 p4{kX2 + a.x + b.x, kZ2 + a.z + b.z};
  return {p4, {p4.x + c.x, p4.z + c.z}};
}

std::array<double, 3> depth_dq(double q2, double q3, double q4, double dist, double lambda)
{
  const double phi = q2 + q3 + q4;
  const double want_x = dist * std::cos(phi), want_z = -dist * std::sin(phi);
  const double e = 1e-6;
  const Vec2 p0 = fk(q2, q3, q4).p4;
  const Vec2 a = fk(q2 + e, q3, q4).p4;
  const Vec2 b = fk(q2, q3 + e, q4).p4;
  // J = [[∂x/∂q2, ∂x/∂q3], [∂z/∂q2, ∂z/∂q3]]
  const double j00 = (a.x - p0.x) / e, j01 = (b.x - p0.x) / e;
  const double j10 = (a.z - p0.z) / e, j11 = (b.z - p0.z) / e;
  // dq = Jᵀ (J Jᵀ + λ² I)⁻¹ want   (특이점 근처 보호: 감쇠 최소제곱)
  const double l2 = lambda * lambda;
  const double m00 = j00 * j00 + j01 * j01 + l2;
  const double m01 = j00 * j10 + j01 * j11;
  const double m11 = j10 * j10 + j11 * j11 + l2;
  const double det = m00 * m11 - m01 * m01;   // λ > 0 이면 항상 양수
  const double y0 = (m11 * want_x - m01 * want_z) / det;
  const double y1 = (-m01 * want_x + m00 * want_z) / det;
  const double d2 = j00 * y0 + j10 * y1;
  const double d3 = j01 * y0 + j11 * y1;
  return {d2, d3, -(d2 + d3)};   // joint4 가 피치를 보상
}

double elbow_index(double q3)
{
  const Vec2 a = kLA;            // q2 = 0 기준 (지표는 q2 에 의존하지 않음)
  const Vec2 b = rot(q3, kLB);
  const Vec2 r{a.x + b.x, a.z + b.z};
  const double nr = std::hypot(r.x, r.z), nb = std::hypot(b.x, b.z);
  if (nr < 1e-12 || nb < 1e-12) {return 0.0;}
  return std::fabs(r.x * b.z - r.z * b.x) / (nr * nb);
}

double elbow_index_dq3(double q3, double eps)
{
  return (elbow_index(q3 + eps) - elbow_index(q3 - eps)) / (2 * eps);
}

double elbow_stretched_q3()
{
  // rot(q3, (1, 0)) = (cos q3, -sin q3) 가 kLA 와 같은 방향일 때
  return -std::atan2(kLA.z, kLA.x);
}

}  // namespace mr_crab
