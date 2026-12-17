#include "mr_crab_control/dance_core.hpp"

#include <algorithm>
#include <cmath>

namespace mr_crab
{

std::vector<DanceStep> default_choreography(const Joints & home)
{
  // (joint1, joint2, joint3, joint4). joint2/3 은 테이블에 닿지 않도록 위쪽 자세 위주로 제한
  const Joints ready{0.0, -0.8, 0.8, 0.3};
  const Joints sway_l{0.6, -0.6, 0.6, 0.0};
  const Joints sway_r{-0.6, -0.6, 0.6, 0.0};
  const Joints nod_up{0.0, -0.6, 0.6, 1.2};
  const Joints nod_dn{0.0, -0.6, 0.6, -0.8};
  const Joints rock_a{0.4, -0.2, 0.2, 0.8};
  const Joints rock_b{-0.4, -0.9, 1.0, 0.0};
  const Joints spin_l{1.5, -0.7, 0.7, 0.3};
  const Joints spin_r{-1.5, -0.7, 0.7, 0.3};

  std::vector<DanceStep> s;
  auto add = [&s](const Joints & pose, std::optional<double> grip) {s.push_back({pose, grip});};
  auto twice = [&add](const Joints & a, const Joints & b) {
      for (int i = 0; i < 2; ++i) {
        add(a, kGripClose);
        add(b, kGripOpen);
      }
    };
  add(ready, kGripOpen);
  twice(sway_l, sway_r);
  add(ready, kGripOpen);
  twice(nod_up, nod_dn);
  add(ready, kGripOpen);
  twice(rock_a, rock_b);
  add(ready, kGripOpen);
  add(spin_l, kGripClose);
  add(spin_r, kGripOpen);
  add(ready, kGripClose);
  add(home, std::nullopt);
  return s;
}

DancePlan plan_dance(const std::vector<DanceStep> & steps, const Joints & start, const DanceParams & p)
{
  DancePlan plan;
  Joints prev = start;
  double t = 0.0;
  for (const auto & step : steps) {
    if (step.grip) {plan.grips.push_back({t, *step.grip});}
    double big = 0;
    for (int j = 0; j < 4; ++j) {big = std::max(big, std::fabs(step.pose[j] - prev[j]));}
    t += std::max(big / p.max_speed, p.min_step);
    plan.points.push_back({step.pose, t});
    prev = step.pose;
  }
  plan.total = t;
  return plan;
}

}  // namespace mr_crab
