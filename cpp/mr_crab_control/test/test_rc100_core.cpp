// rc100_core 시험 (ROS·gtest 불필요: 표준 라이브러리만으로 빌드해 실패하면 0 이 아닌 값으로 끝난다)
//   colcon test --packages-select mr_crab_control   또는 빌드된 test_rc100_core 를 직접 실행
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "mr_crab_control/omx_planar.hpp"
#include "mr_crab_control/rc100_core.hpp"

namespace
{
int g_fail = 0;
#define CHECK(cond) do {if (!(cond)) {std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); ++g_fail;}} while (0)
#define CHECK_NEAR(a, b, tol) do {const double a_ = (a), b_ = (b); if (!(std::fabs(a_ - b_) <= (tol))) { \
  std::printf("FAIL %s:%d: %s = %.10g, expected %.10g\n", __FILE__, __LINE__, #a, a_, b_); ++g_fail;}} while (0)

using namespace mr_crab;

const Joints kReady{0.0, -1.0, 1.0, 0.0};   // ready.json

std::vector<std::uint16_t> feed_all(Rc100Parser & p, const std::vector<std::uint8_t> & bytes)
{
  std::vector<std::uint16_t> got;
  for (auto b : bytes) {
    std::uint16_t v;
    if (p.feed(b, v)) {got.push_back(v);}
  }
  return got;
}

void test_parser()
{
  // ROBOTIS e-Manual 의 RC-100 예: U(1) + 1번(16) = 17
  Rc100Parser p;
  auto got = feed_all(p, {0xFF, 0x55, 0x11, 0xEE, 0x00, 0xFF});
  CHECK(got.size() == 1 && got[0] == (kRcUp | kRc1));

  // 앞에 쓰레기 바이트, 0xFF 가 두 번, 연속 패킷, 상위 바이트(5·6번)
  std::uint8_t a[6], b[6];
  rc100_encode(kRc5 | kRcLeft, a);
  rc100_encode(0, b);
  std::vector<std::uint8_t> bytes = {0x12, 0x55, 0xFF};
  bytes.insert(bytes.end(), a, a + 6);
  bytes.insert(bytes.end(), b, b + 6);
  got = feed_all(p, bytes);
  CHECK(got.size() == 2 && got[0] == (kRc5 | kRcLeft) && got[1] == 0);

  // 반전 바이트가 안 맞으면 버리고 다음 패킷은 받는다
  Rc100Parser q;
  rc100_encode(kRc6, a);
  got = feed_all(q, {0xFF, 0x55, 0x10, 0x00, 0x00, 0xFF, a[0], a[1], a[2], a[3], a[4], a[5]});
  CHECK(got.size() == 1 && got[0] == kRc6);
  CHECK(q.bad_packets() == 1);

  CHECK(rc100_names(kRcUp | kRcLeft | kRc1) == "U+L+1");
  CHECK(rc100_names(0) == "-");
}

/// 버튼을 seconds 동안 누르고 있으면서 50 Hz 로 step. 팔은 목표를 바로 따라간다고 본다
Joints hold(JogController & c, std::uint16_t buttons, double & t, double seconds, Joints cur, bool * limited = nullptr)
{
  for (double end = t + seconds; t < end; t += 0.02) {
    c.on_buttons(buttons, t);
    const JogOutput o = c.step(t, &cur);
    if (limited && o.limited) {*limited = true;}
    if (o.publish) {cur = o.target;}
  }
  return cur;
}

void test_yaw_jog()
{
  JogController c(JogParams{});
  double t = 0;
  const Joints after = hold(c, kRcLeft, t, 1.0, kReady);
  CHECK_NEAR(after[0], 0.5, 0.03);          // 0.5 rad/s × 1 s
  CHECK_NEAR(after[1], kReady[1], 1e-12);   // 다른 관절은 그대로
  const Joints back = hold(c, kRcRight, t, 1.0, after);
  CHECK_NEAR(back[0], 0.0, 0.03);
}

void test_planar_jog_keeps_pitch()
{
  JogController c(JogParams{});
  double t = 0;
  const PlanarPose p0 = fk(kReady[1], kReady[2], kReady[3]);
  const Joints up = hold(c, kRcUp, t, 0.5, kReady);
  const PlanarPose p1 = fk(up[1], up[2], up[3]);
  CHECK_NEAR(p1.p4.z - p0.p4.z, 0.02, 0.003);   // 0.04 m/s × 0.5 s
  CHECK_NEAR(p1.p4.x - p0.p4.x, 0.0, 0.002);
  CHECK_NEAR(up[1] + up[2] + up[3], kReady[1] + kReady[2] + kReady[3], 1e-9);   // 그리퍼 피치 유지

  const Joints fwd = hold(c, kRc1, t, 0.5, up);
  const PlanarPose p2 = fk(fwd[1], fwd[2], fwd[3]);
  CHECK_NEAR(p2.p4.x - p1.p4.x, 0.02, 0.003);
  CHECK_NEAR(p2.p4.z - p1.p4.z, 0.0, 0.002);
}

void test_limits()
{
  // ready 자세에서 바로 내리면 팔이 접히다 joint3 한계(1.4)에서 멈춘다
  JogController c0(JogParams{});
  double t = 0;
  bool limited = false;
  const Joints folded = hold(c0, kRcDown, t, 10.0, kReady, &limited);
  CHECK(limited);
  CHECK(folded[2] <= kJoint3.hi);
  CHECK(folded[2] > kJoint3.hi - 0.01);

  // 앞으로 내민 뒤 계속 내리면 최소 높이(5 cm)에서 멈춘다
  JogController c(JogParams{});
  t = 0;
  limited = false;
  const Joints ahead = hold(c, kRc1, t, 2.0, kReady);
  const Joints low = hold(c, kRcDown, t, 10.0, ahead, &limited);
  const PlanarPose pl = fk(low[1], low[2], low[3]);
  CHECK(limited);
  CHECK(std::min(pl.p4.z, pl.tip.z) >= 0.05 - 1e-9);
  CHECK(std::min(pl.p4.z, pl.tip.z) < 0.05 + 0.002);

  // 계속 앞으로 밀면 팔이 펴지는 팔꿈치 특이점 앞에서 멈춘다 (지표 0.10 아래로 안 들어감)
  JogController d(JogParams{});
  t = 0;
  limited = false;
  const Joints reach = hold(d, kRc1 | kRcUp, t, 15.0, kReady, &limited);
  CHECK(limited);
  CHECK(elbow_index(reach[2]) >= 0.10 - 1e-9);
  CHECK(kJoint2.lo <= reach[1] && reach[1] <= kJoint2.hi);
  CHECK(kJoint3.lo <= reach[2] && reach[2] <= kJoint3.hi);
  CHECK(kJoint4.lo <= reach[3] && reach[3] <= kJoint4.hi);

  // joint1 범위
  JogParams p;
  p.pan_max = 0.2;
  JogController e(p);
  t = 0;
  const Joints yaw = hold(e, kRcLeft, t, 3.0, kReady);
  CHECK_NEAR(yaw[0], 0.2, 1e-12);

  // 안전 범위 밖(접힌 홈 자세)에서는 위아래·앞뒤가 막히고 안내가 나온다. 좌우는 된다
  const Joints home{0.04, -2.06, 1.53, 0.72};
  JogController f(JogParams{});
  t = 0;
  limited = false;
  const Joints h = hold(f, kRcUp | kRcLeft, t, 0.5, home, &limited);
  CHECK(limited);
  CHECK_NEAR(h[1], home[1], 1e-12);
  CHECK(h[0] > home[0] + 0.1);
  CHECK(f.note().find("4번") != std::string::npos);
}

void test_lead_and_timeout()
{
  // 팔이 안 따라오면(cur 고정) 목표는 max_lead 근처에서 더 나가지 않는다
  JogController c(JogParams{});
  Joints target = kReady;
  for (double t = 0; t < 3.0; t += 0.02) {
    c.on_buttons(kRcLeft, t);
    const JogOutput o = c.step(t, &kReady);
    if (o.publish) {target = o.target;}
  }
  CHECK(target[0] > 0.1);
  CHECK(target[0] < 0.15 + 0.02);

  // 패킷이 끊기면(timeout 0.3 s) 버튼을 뗀 것으로 보고 멈춘다
  JogController d(JogParams{});
  d.on_buttons(kRcLeft, 0.0);
  CHECK(d.buttons(0.2) == kRcLeft);
  CHECK(d.buttons(0.31) == 0);
  Joints cur = kReady;
  for (double t = 0; t < 2.0; t += 0.02) {   // 처음 한 번만 받고 그 뒤로 패킷 없음
    const JogOutput o = d.step(t, &cur);
    if (o.publish) {cur = o.target;}
  }
  CHECK(cur[0] < 0.5 * 0.3 + 0.03);   // timeout 동안만 움직임
}

void test_events()
{
  JogController c(JogParams{});
  Joints cur = kReady;
  c.on_buttons(kRc5, 0.0);
  CHECK(c.step(0.0, &cur).gripper == +1);
  c.on_buttons(kRc5, 0.02);
  CHECK(c.step(0.02, &cur).gripper == 0);   // 누르고 있어도 한 번만
  c.on_buttons(kRc6, 0.04);
  CHECK(c.step(0.04, &cur).gripper == -1);
  c.on_buttons(kRc4, 0.06);
  CHECK(c.step(0.06, &cur).ready);
  c.on_buttons(0, 0.08);
  CHECK(!c.step(0.08, &cur).ready);

  // 정지: 조그 중에 2번 → 목표 = 지금 자세로 바로 보내고, 누르고 있는 동안은 움직이지 않음
  JogController d(JogParams{});
  double t = 0;
  cur = hold(d, kRcLeft, t, 0.5, kReady);
  const Joints actual{cur[0] - 0.05, cur[1], cur[2], cur[3]};   // 실제 팔은 조금 뒤처져 있음
  d.on_buttons(kRc2 | kRcLeft, t);
  JogOutput o = d.step(t, &actual);
  CHECK(o.stop && o.publish);
  CHECK_NEAR(o.target[0], actual[0], 1e-12);
  t += 0.02;
  d.on_buttons(kRc2 | kRcLeft, t);
  o = d.step(t, &actual);
  CHECK(!o.publish);

  // joint_states 전이면 움직이지 않지만 그리퍼 같은 버튼은 알려 준다
  JogController e(JogParams{});
  e.on_buttons(kRc5 | kRcLeft, 0.0);
  o = e.step(0.0, nullptr);
  CHECK(!o.ok && !o.publish && o.gripper == +1);
}
}  // namespace

int main()
{
  test_parser();
  test_yaw_jog();
  test_planar_jog_keeps_pitch();
  test_limits();
  test_lead_and_timeout();
  test_events();
  if (g_fail) {
    std::printf("%d 개 실패\n", g_fail);
    return 1;
  }
  std::printf("모두 통과\n");
  return 0;
}
