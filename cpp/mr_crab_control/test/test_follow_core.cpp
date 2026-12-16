// follow_core / omx_planar 시험 (ROS·gtest 불필요: 표준 라이브러리만으로 빌드해 실패하면 0 이 아닌 값으로 끝난다)
//   colcon test --packages-select mr_crab_control   또는 빌드된 test_follow_core 를 직접 실행
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <string>

#include "mr_crab_control/dance_core.hpp"
#include "mr_crab_control/follow_core.hpp"
#include "mr_crab_control/go_home_core.hpp"
#include "mr_crab_control/omx_planar.hpp"
#include "mr_crab_control/teleop_core.hpp"

namespace
{
int g_fail = 0;
#define CHECK(cond) do {if (!(cond)) {std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); ++g_fail;}} while (0)
#define CHECK_NEAR(a, b, tol) do {const double a_ = (a), b_ = (b); if (!(std::fabs(a_ - b_) <= (tol))) { \
  std::printf("FAIL %s:%d: %s = %.10g, expected %.10g\n", __FILE__, __LINE__, #a, a_, b_); ++g_fail;}} while (0)

using namespace mr_crab;

// 값은 hand_follow.py 의 depth_dq 와 같은 식을 Python 으로 계산한 것
void test_depth_dq_matches_python()
{
  const auto d = depth_dq(-0.3, -0.9, 0.4, 0.01);
  CHECK_NEAR(d[0], 0.135916786, 1e-8);
  CHECK_NEAR(d[1], -0.229275066, 1e-8);
  CHECK_NEAR(d[2], 0.093358280, 1e-8);
  // 카메라 피치(q2+q3+q4)는 그대로, joint4 는 시선 방향으로 dist 만큼 이동
  // (감쇠 λ 를 거의 0 으로 둔다. 기본 λ = 0.01 이면 ready 자세에서 이동량이 1% 남짓 줄어든다)
  const double q2 = -1.0, q3 = 1.0, q4 = 0.0, dist = 1e-5;   // 작게: 선형화 오차(dist²)가 묻히게
  const auto e = depth_dq(q2, q3, q4, dist, 1e-9);
  CHECK_NEAR(e[0] + e[1] + e[2], 0.0, 1e-12);
  const Vec2 a = fk(q2, q3, q4).p4, b = fk(q2 + e[0], q3 + e[1], q4 + e[2]).p4;
  const double phi = q2 + q3 + q4;
  CHECK_NEAR(b.x - a.x, dist * std::cos(phi), 1e-8);
  CHECK_NEAR(b.z - a.z, -dist * std::sin(phi), 1e-8);
}

// singularity_analysis 의 정의(위치 Jacobian 두 열 c2, c3 사이 각의 sin)와 같은지 (https://github.com/yoonheon051/singularity_analysis)
void test_elbow_index_definition()
{
  CHECK_NEAR(elbow_index(-0.9), 0.246233649, 1e-8);
  CHECK_NEAR(elbow_index(1.0), 0.950347308, 1e-8);
  CHECK_NEAR(elbow_index(elbow_stretched_q3()), 0.0, 1e-12);
  CHECK_NEAR(elbow_stretched_q3(), -1.3854483768, 1e-9);
  const double e = 1e-7;
  for (double q2 : {-1.0, 0.0, 0.8}) {
    for (double q3 : {-1.3, -0.7, 0.0, 0.9, 1.35}) {
      const Vec2 p = fk(q2, q3, 0).p4, a = fk(q2 + e, q3, 0).p4, b = fk(q2, q3 + e, 0).p4;
      const double c2x = (a.x - p.x) / e, c2z = (a.z - p.z) / e, c3x = (b.x - p.x) / e, c3z = (b.z - p.z) / e;
      const double s = std::fabs(c2x * c3z - c2z * c3x) / (std::hypot(c2x, c2z) * std::hypot(c3x, c3z));
      CHECK_NEAR(elbow_index(q3), s, 1e-5);
    }
  }
  // 기울기: 펴지는 쪽(q3 감소)으로 가면 지표가 줄어든다
  CHECK(elbow_index_dq3(-1.0) > 0);
}

void test_damper_bound()
{
  CHECK(std::isinf(damper_bound(0.3, 0.1, 0.3, 2.0, 0.0)));
  CHECK_NEAR(damper_bound(0.2, 0.1, 0.3, 2.0, 0.0), -0.4, 1e-12);
  CHECK_NEAR(damper_bound(0.1, 0.1, 0.3, 2.0, 0.0), 0.0, 1e-12);
  CHECK_NEAR(damper_bound(0.05, 0.1, 0.3, 2.0, 1.0), 0.05, 1e-12);
}

void test_one_euro()
{
  OneEuro f(1.0, 4.0);
  CHECK_NEAR(f(0.3, 10.0), 0.3, 0);
  for (int i = 1; i < 50; ++i) {CHECK_NEAR(f(0.3, 10.0 + i / 30.0), 0.3, 1e-12);}
  CHECK_NEAR(f(0.9, 10.0 + 49 / 30.0), 0.3, 0);   // 시간이 안 흐르면 값 유지
}

Observation obs_at(double t, double size, std::uint32_t flags = 0)
{
  Observation o;
  o.t = t;
  o.dt = 1.0 / 30;
  o.size = size;
  o.flags = flags;
  return o;
}

void test_needs_joint_states_and_events()
{
  FollowController c{Params{}};
  CHECK(!c.step(obs_at(1.0, 0.2), nullptr).ok);
  const Joints cur{0.1, -1.0, 1.0, 0.0};
  Output o = c.step(obs_at(1.1, 0.2, kAbsent), &cur);
  CHECK(o.ok && c.has_target());
  // 정지 제스처: 목표가 지금 자세가 되고 바로 보낸다
  const Joints moved{0.2, -0.9, 0.9, 0.1};
  o = c.step(obs_at(1.2, 0.2, kStop | kHold), &moved);
  CHECK(o.publish);
  for (int j = 0; j < 4; ++j) {CHECK_NEAR(o.target[j], moved[j], 0);}
  // hold 중에는 손이 화면 끝에 있어도 목표가 그대로
  Observation side = obs_at(1.3, 0.2, kHold);
  side.x = 0.95;
  o = c.step(side, &moved);
  for (int j = 0; j < 4; ++j) {CHECK_NEAR(c.target()[j], moved[j], 0);}
  // paused 중에는 보내지 않고, resync 로 지금 자세에서 다시 시작하되 그 자세를 다시 보내지 않는다
  const Joints home{0.0, -1.0, 1.0, 0.0};
  side.flags = kPaused;
  side.t = 1.4;
  CHECK(!c.step(side, &home).publish);
  Observation back = obs_at(1.5, 0.2, kResync | kHold);
  o = c.step(back, &home);
  CHECK(!o.publish);
  for (int j = 0; j < 4; ++j) {CHECK_NEAR(c.target()[j], home[j], 0);}
}

struct LoopResult
{
  double min_target_s = 1.0, min_cur_s = 1.0, final_q3 = 0;
  int elbow_limited = 0;
};

// 손이 계속 멀리 있어(크기가 기준의 절반) 팔이 계속 앞으로 뻗는 상황을 닫힌 루프로 돌린다.
// 팔은 마지막 명령으로 1차 지연(80 ms). back_after > 0 이면 그 시각부터 손이 가까워져 뒤로 물러난다.
LoopResult run_far_hand(bool avoid, double seconds, double back_after = -1)
{
  Params p;
  p.avoid_elbow = avoid;
  p.max_travel = 1.0;   // 한 번의 추적 거리 제한 대신 특이점 감속만 보이게
  FollowController c(p);
  Joints cur{0.0, -1.0, 1.0, 0.0}, cmd = cur;   // ready.json
  LoopResult r;
  const double dt = 1.0 / 30;
  for (int k = 0; k * dt < seconds; ++k) {
    const double t = 100.0 + k * dt;
    const double size = k < 30 ? 0.2 : (back_after > 0 && k * dt > back_after ? 0.4 : 0.1);
    Observation o = obs_at(t, size, k == 0 ? std::uint32_t{kAbsent} : 0u);
    o.dt = k == 0 ? 0.0 : dt;
    for (int j = 0; j < 4; ++j) {cur[j] += (cmd[j] - cur[j]) * std::min(1.0, dt / 0.08);}
    const Output out = c.step(o, &cur);
    if (out.publish) {cmd = out.target;}
    r.min_target_s = std::min(r.min_target_s, out.elbow_s);
    r.min_cur_s = std::min(r.min_cur_s, elbow_index(cur[2]));
    r.elbow_limited += out.elbow_limited ? 1 : 0;
  }
  r.final_q3 = cur[2];
  return r;
}

void test_far_hand_stops_before_elbow_singularity()
{
  const LoopResult off = run_far_hand(false, 20.0);
  const LoopResult on = run_far_hand(true, 20.0);
  std::printf("  감속 없음: 최소 지표 %.4f (목표) / %.4f (팔), 끝 q3 %.3f\n", off.min_target_s, off.min_cur_s, off.final_q3);
  std::printf("  감속 있음: 최소 지표 %.4f (목표) / %.4f (팔), 끝 q3 %.3f, 감속 %d 프레임\n", on.min_target_s, on.min_cur_s,
    on.final_q3, on.elbow_limited);
  CHECK(off.min_target_s < 0.10);          // 감속이 없으면 경계 안으로 들어간다
  CHECK(on.min_target_s >= 0.10 - 1e-6);   // 감속이 있으면 경계 앞에서 멈춘다
  CHECK(on.min_cur_s >= 0.10 - 1e-6);
  CHECK(on.min_target_s < 0.12);           // 너무 일찍 멈추지는 않는다
  CHECK(on.elbow_limited > 0);
  // 경계 앞에서 멈춘 뒤 손이 가까워지면 뒤로 물러날 수 있어야 한다 (안전한 방향은 막지 않음)
  const LoopResult back = run_far_hand(true, 30.0, 20.0);
  CHECK(back.final_q3 > on.final_q3 + 0.05);
}

// ── hand_teleop ──
const Joints kTeleopPose{0.0, -0.6, 0.7, -0.1};   // teleop_pose.json

void test_solve_ik()
{
  const Vec2 target = fk(-0.6, 0.7, 0).p4;
  const IkResult r = solve_ik({target.x, target.z + 0.04}, -0.6, 0.7);
  CHECK(r.ok);
  const Vec2 p = fk(r.q2, r.q3, 0).p4;
  CHECK_NEAR(p.x, target.x, 1e-4);
  CHECK_NEAR(p.z, target.z + 0.04, 1e-4);
  CHECK(!solve_ik({0.6, 0.3}, -0.6, 0.7).ok);   // 팔이 닿지 않는 곳
}

/// 손을 (x, y) 에 seconds 동안 두고 닫힌 루프로 돌린다 (팔은 1차 지연 80 ms)
Joints run_teleop(TeleopController & c, double x, double y, double seconds, Joints cur, double * min_s = nullptr,
  std::string * note = nullptr)
{
  Joints cmd = cur;
  const double dt = 1.0 / 30;
  for (int k = 0; k * dt < seconds; ++k) {
    Observation o = obs_at(100.0 + k * dt, 0.2, k == 0 ? std::uint32_t{kAbsent} : 0u);
    o.dt = k == 0 ? 0.0 : dt;
    o.x = x;
    o.y = y;
    o.has_pose = true;
    o.pose = kTeleopPose;
    for (int j = 0; j < 4; ++j) {cur[j] += (cmd[j] - cur[j]) * std::min(1.0, dt / 0.08);}
    const Output out = c.step(o, &cur);
    if (out.publish) {cmd = out.target;}
    if (min_s) {*min_s = std::min(*min_s, out.elbow_s);}
  }
  if (note) {*note = c.note();}
  return cur;
}

void test_teleop_maps_hand_to_pose()
{
  TeleopController c{TeleopParams{}};
  // 기준 자세(관측의 pose)가 없으면 움직이지 않는다
  const Joints ready{0.0, -1.0, 1.0, 0.0};
  CHECK(!c.step(obs_at(1.0, 0.2, kAbsent), &ready).ok);
  // 손이 가운데면 기준 자세로 간다
  TeleopController c2{TeleopParams{}};
  const Joints q = run_teleop(c2, 0.5, 0.5, 6.0, ready);
  for (int j = 0; j < 4; ++j) {CHECK_NEAR(q[j], kTeleopPose[j], 2e-3);}
  // 손이 화면 오른쪽 끝·위쪽 끝이면 joint1 = -yaw_range, joint4 위치가 z_range 만큼 위, 피치 유지
  TeleopController c3{TeleopParams{}};
  const Joints r = run_teleop(c3, 1.0, 0.0, 8.0, ready);
  CHECK_NEAR(r[0], -0.8, 2e-3);
  const Vec2 p0 = fk(kTeleopPose[1], kTeleopPose[2], kTeleopPose[3]).p4, p = fk(r[1], r[2], r[3]).p4;
  CHECK_NEAR(p.z - p0.z, 0.08, 1e-3);
  CHECK_NEAR(p.x, p0.x, 1e-3);
  CHECK_NEAR(r[1] + r[2] + r[3], kTeleopPose[1] + kTeleopPose[2] + kTeleopPose[3], 2e-3);
}

void test_teleop_stops_before_elbow_singularity()
{
  // 높이 범위를 크게 하면 손을 위로 올렸을 때 원본은 팔이 완전히 펴진다
  TeleopParams p;
  p.z_range = 0.25;
  p.avoid_elbow = false;
  TeleopController off(p);
  double min_off = 1.0;
  run_teleop(off, 0.5, 0.0, 10.0, {0.0, -1.0, 1.0, 0.0}, &min_off);
  p.avoid_elbow = true;
  TeleopController on(p);
  double min_on = 1.0;
  std::string note;
  run_teleop(on, 0.5, 0.0, 10.0, {0.0, -1.0, 1.0, 0.0}, &min_on, &note);
  std::printf("  teleop z_range 0.25, 손 위쪽 끝: 특이점 한계 없음 최소 지표 %.4f / 있음 %.4f (\"%s\")\n", min_off, min_on,
    note.c_str());
  CHECK(min_off < 0.10);
  CHECK(min_on >= 0.10 - 1e-9);
  CHECK(min_on < 0.12);
  CHECK(note.find("특이점") != std::string::npos);
}

// ── go_home ──
void test_parse_pose_json()
{
  PoseList pose;
  std::string err;
  // 저장소의 home.json 과 같은 내용. 파일 순서가 지켜져야 한다 (go_home.py 도 이 순서로 joint_names 를 보낸다)
  CHECK(parse_pose_json("{\"joint1\": 0.0399, \"joint2\": -2.0571, \"joint3\": 1.5278, \"joint4\": 0.7225}\n", pose, err));
  CHECK(pose.size() == 4);
  if (pose.size() == 4) {
    CHECK(pose[0].first == "joint1" && pose[3].first == "joint4");
    CHECK_NEAR(pose[1].second, -2.0571, 0);
    CHECK_NEAR(pose[2].second, 1.5278, 0);
  }
  CHECK(parse_pose_json(" {\n  \"b\" : 1e-1 ,\"a\":-0}  ", pose, err) && pose.size() == 2 && pose[0].first == "b");
  for (const char * bad : {"", "[]", "{}", "{\"a\": }", "{\"a\": 1,}", "{\"a\": 1} x", "{\"a\": \"1\"}",
      "{\"a\": 1, \"a\": 2}", "{\"a\" 1}", "{\"a\": 1", "{a: 1}"})
  {
    err.clear();
    CHECK(!parse_pose_json(bad, pose, err));
    CHECK(!err.empty());
  }
}

void test_plan_home()
{
  const PoseList home{{"joint1", 0.0399}, {"joint2", -2.0571}, {"joint3", 1.5278}, {"joint4", 0.7225}};
  std::map<std::string, double> state{{"joint1", 0.0}, {"joint2", -1.0}, {"joint3", 1.0}, {"joint4", 0.0}};
  CHECK(has_all_joints(home, state));
  // bringup 자세 → 홈: joint2 가 1.0571 rad 로 가장 많이 움직임 → 1.0571 / 0.35 = 3.02 s
  HomePlan plan = plan_home(home, state);
  CHECK_NEAR(plan.delta, 1.0571, 1e-12);
  CHECK_NEAR(plan.duration, 1.0571 / 0.35, 1e-12);
  CHECK(!plan.already_home);
  // 조금만 떨어져 있으면 최소 3 s, 아주 멀면 최대 20 s
  state = {{"joint1", 0.0}, {"joint2", -2.0}, {"joint3", 1.5}, {"joint4", 0.7}};
  CHECK_NEAR(plan_home(home, state).duration, 3.0, 0);
  state["joint1"] = 0.0399 + 8.0;
  CHECK_NEAR(plan_home(home, state).duration, 20.0, 0);
  // 0.02 rad 미만이면 이미 홈 (go_home.py 와 같은 경계: delta < 0.02)
  state = {{"joint1", 0.0399 + 0.019}, {"joint2", -2.0571}, {"joint3", 1.5278}, {"joint4", 0.7225}, {"gripper", 0.3}};
  CHECK(plan_home(home, state).already_home);
  state["joint3"] = 1.5278 - 0.021;
  CHECK(!plan_home(home, state).already_home);
  // 관절이 빠지면 has_all_joints 가 false (go_home 은 이때 이동하지 않고 1 로 끝난다)
  state.erase("joint4");
  CHECK(!has_all_joints(home, state));
}

// ── dance ──
void test_dance_plan()
{
  const Pose4 home{0.0399, -2.0571, 1.5278, 0.7225};
  const auto steps = default_choreography(home);
  CHECK(steps.size() == 20);
  CHECK(!steps.back().grip.has_value());   // 마지막 홈 복귀에서는 그리퍼를 건드리지 않는다
  CHECK(steps.back().pose == home);
  // 춤 자세가 모두 omx_planar 의 관절 범위 안 (마지막 홈 자세는 접힌 자세라 joint2 가 이 범위 밖일 수 있어 뺀다)
  for (size_t k = 0; k + 1 < steps.size(); ++k) {
    const auto & st = steps[k];
    CHECK(kJoint2.lo <= st.pose[1] && st.pose[1] <= kJoint2.hi);
    CHECK(kJoint3.lo <= st.pose[2] && st.pose[2] <= kJoint3.hi);
    CHECK(kJoint4.lo <= st.pose[3] && st.pose[3] <= kJoint4.hi);
    if (st.grip) {CHECK(*st.grip == kGripOpen || *st.grip == kGripClose);}
  }
  const Pose4 ready{0.0, -1.0, 1.0, 0.0};
  const DancePlan plan = plan_dance(steps, ready);
  CHECK(plan.points.size() == 20);
  CHECK(plan.grips.size() == 19);
  // 첫 구간: bringup 자세 → READY [0, -0.8, 0.8, 0.3], 가장 큰 변위 0.3 → 0.25 s 지만 최소 0.7 s
  CHECK_NEAR(plan.points[0].t, 0.7, 1e-12);
  CHECK_NEAR(plan.grips[0].t, 0.0, 0);
  // 둘째 구간: READY → SWAY_L, joint1 0.6 → 0.5 s → 최소 0.7 s. 그리퍼(닫기)는 이 구간 시작 시각
  CHECK_NEAR(plan.grips[1].t, 0.7, 1e-12);
  CHECK(plan.grips[1].position == kGripClose);
  // SWAY_L → SWAY_R: joint1 1.2 → 1.0 s
  CHECK_NEAR(plan.points[2].t - plan.points[1].t, 1.0, 1e-12);
  // 시각은 늘어나기만 하고, 마지막 점 시각이 총 시간
  for (size_t k = 1; k < plan.points.size(); ++k) {CHECK(plan.points[k].t > plan.points[k - 1].t);}
  CHECK(plan.total == plan.points.back().t);
  CHECK(plan.total > 20.0 && plan.total < 23.0);   // README: 약 22초
  // 느리게 하면 길어진다
  DanceParams slow;
  slow.max_speed = 0.6;
  CHECK(plan_dance(steps, ready, slow).total > plan.total);
}

}  // namespace

int main()
{
  test_depth_dq_matches_python();
  test_elbow_index_definition();
  test_damper_bound();
  test_one_euro();
  test_needs_joint_states_and_events();
  test_far_hand_stops_before_elbow_singularity();
  test_solve_ik();
  test_teleop_maps_hand_to_pose();
  test_teleop_stops_before_elbow_singularity();
  test_parse_pose_json();
  test_plan_home();
  test_dance_plan();
  if (g_fail) {
    std::printf("%d 개 실패\n", g_fail);
    return 1;
  }
  std::printf("모두 통과\n");
  return 0;
}
