// OpenManipulator-X 평면 기구학 — ROS 와 무관한 순수 계산 (표준 라이브러리만 사용)
//
// joint2/3/4 는 모두 y축 회전이라 팔은 (x, z) = (앞, 위) 평면 안에서 움직인다. 값은 hand_follow.py 와 같다
// (URDF open_manipulator_x_arm.urdf.xacro, 단위 m / rad).
//
// 팔꿈치 특이점 지표 (singularity_analysis 의 elbow 지표와 같은 정의. 출처: https://github.com/yoonheon051/singularity_analysis):
//   joint4 위치 p4 의 Jacobian 두 열 c2 = ∂p4/∂q2, c3 = ∂p4/∂q3 사이 각의 sin.
//   평면에서는 c2 ⟂ r (joint2 → p4), c3 ⟂ b (joint3 → p4) 이므로 s = |r × b| / (|r||b|).
//   팔이 완전히 펴지거나 접히면 0. 두 링크 사이 각만으로 정해지므로 q3 에만 의존한다.
//   OMX 에서는 펴지는 쪽 특이점(q3 ≈ -1.385 rad)이 joint3 한계(-1.5) 안에 있다. 접히는 쪽(≈ +1.756)은 한계 밖.
#pragma once

#include <algorithm>
#include <array>

namespace mr_crab
{

using Joints = std::array<double, 4>;   // joint1 ~ joint4 (rad)
inline const char * const kArmJoints[4] = {"joint1", "joint2", "joint3", "joint4"};
constexpr double kPi = 3.14159265358979323846;

/// min(max()) 순서 그대로 (Python 판과 비트 단위로 같은 결과를 내야 하므로 std::clamp 로 바꾸지 않음)
inline double clamp(double v, double lo, double hi) {return std::min(std::max(v, lo), hi);}

struct Vec2
{
  double x;
  double z;
};

constexpr double kX2 = 0.012;    // joint2 위치 (베이스 기준)
constexpr double kZ2 = 0.0765;
constexpr Vec2 kLA{0.024, 0.128};   // joint2 → joint3
constexpr Vec2 kLB{0.124, 0.0};     // joint3 → joint4
constexpr Vec2 kLC{0.126, 0.0};     // joint4 → 끝점(end effector)

struct Range
{
  double lo;
  double hi;
};
constexpr Range kJoint2{-1.5, 1.5};
constexpr Range kJoint3{-1.5, 1.4};
constexpr Range kJoint4{-1.7, 1.97};

inline bool in_range(double v, Range r) {return r.lo <= v && v <= r.hi;}

/// y축 회전: 양(+)이면 위쪽(+z) 벡터가 앞쪽(+x)으로 기운다
Vec2 rot(double th, Vec2 v);

struct PlanarPose
{
  Vec2 p4;    // joint4 위치
  Vec2 tip;   // 끝점 위치
};

/// 카메라 자세(피치) φ = q2+q3+q4, 시선 방향은 (cosφ, -sinφ)
PlanarPose fk(double q2, double q3, double q4);

/// 카메라(link5)를 자세는 그대로 두고 시선 방향으로 dist(m) 평행 이동시키는 관절 변화 (dq2, dq3, dq4).
/// hand_follow.py 의 depth_dq 와 같은 계산 (전진 차분 Jacobian + 감쇠 최소제곱 λ, joint4 가 피치 보상)
std::array<double, 3> depth_dq(double q2, double q3, double q4, double dist, double lambda = 0.01);

/// 팔꿈치 특이점 지표 0~1 (0 = 특이점)
double elbow_index(double q3);

/// ∂s/∂q3 (중앙 차분). s 는 q2, q4 에 의존하지 않으므로 기울기의 나머지 성분은 0
double elbow_index_dq3(double q3, double eps = 1e-6);

/// 팔이 완전히 펴지는 q3 (s = 0)
double elbow_stretched_q3();

}  // namespace mr_crab
