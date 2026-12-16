// dance 의 계산 부분 (ROS 와 무관): 안무와 궤적·그리퍼 일정 만들기. dance.py 와 같은 안무·규칙.
// 구간 시간 = max(그 구간에서 가장 많이 움직이는 관절의 변위 / max_speed, min_step).
// 그리퍼 명령은 그 자세로 움직이기 시작하는 시각에 보낸다.
#pragma once

#include <array>
#include <optional>
#include <vector>

namespace mr_crab
{

using Pose4 = std::array<double, 4>;   // joint1~4 (rad)

struct DanceStep
{
  Pose4 pose;
  std::optional<double> grip;   // 그리퍼 간격 (m). 없으면 그대로 둔다
};

struct DanceParams
{
  double max_speed = 1.2;   // rad/s, 한 구간에서 가장 많이 움직이는 관절 기준
  double min_step = 0.7;    // 구간 최소 시간 (s)
};

// 그리퍼 간격 (m). URDF 한계는 -0.011 ~ 0.02. 물건이 없으므로 닫을 때도 끝까지 조이지 않는다
constexpr double kGripOpen = 0.019;
constexpr double kGripClose = -0.006;

/// dance.py 의 STEPS: 흔들기 → 끄덕이기 → 흔들흔들 → 돌기 → 홈
std::vector<DanceStep> default_choreography(const Pose4 & home);

struct DancePoint
{
  Pose4 pose;
  double t;   // 시작부터 이 자세에 도착하는 시각 (s)
};

struct GripEvent
{
  double t;          // 시작부터 몇 초에
  double position;   // 그리퍼 간격 (m)
};

struct DancePlan
{
  std::vector<DancePoint> points;
  std::vector<GripEvent> grips;
  double total = 0;
};

/// start = 지금 팔 자세
DancePlan plan_dance(const std::vector<DanceStep> & steps, const Pose4 & start, const DanceParams & p = {});

}  // namespace mr_crab
