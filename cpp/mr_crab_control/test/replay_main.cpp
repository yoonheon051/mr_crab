// 관측 CSV 를 FollowController / TeleopController 에 차례로 넣고 결과를 CSV 로 내보낸다 (ROS 불필요).
// test/compare_with_python.py 가 원본 hand_follow.py / hand_teleop.py 의 control() 결과와 비교할 때 쓴다.
//
// 사용: replay_follow follow <avoid_elbow 0|1> <max_travel> < input.csv > output.csv
//       replay_follow teleop <avoid_elbow 0|1> <z_range>    < input.csv > output.csv
// input.csv : t,dt,x,y,size,flags,c1,c2,c3,c4[,p1,p2,p3,p4]
//             c1~c4 는 첫 줄만 씀 (이후 팔은 아래 1차 지연 모델로 움직인다). p1~p4 는 teleop 기준 자세
// output.csv: published,t1,t2,t3,t4,vp,vt,vd,note,elbow_s,cur_elbow_s
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "mr_crab_control/follow_core.hpp"
#include "mr_crab_control/omx_planar.hpp"
#include "mr_crab_control/teleop_core.hpp"

int main(int argc, char ** argv)
{
  const bool teleop = argc > 1 && std::strcmp(argv[1], "teleop") == 0;
  const bool avoid = argc > 2 ? std::atoi(argv[2]) != 0 : true;
  mr_crab::Params fp;
  mr_crab::TeleopParams tp;
  fp.avoid_elbow = tp.avoid_elbow = avoid;
  if (argc > 3) {
    if (teleop) {tp.z_range = std::atof(argv[3]);} else {fp.max_travel = std::atof(argv[3]);}
  }
  mr_crab::FollowController follow(fp);
  mr_crab::TeleopController tele(tp);

  std::string line;
  std::getline(std::cin, line);   // 머리글
  std::printf("published,t1,t2,t3,t4,vp,vt,vd,note,elbow_s,cur_elbow_s\n");
  bool first = true;
  mr_crab::Joints cur{}, cmd{};
  while (std::getline(std::cin, line)) {
    std::vector<double> v;
    std::stringstream ss(line);
    std::string cell;
    while (std::getline(ss, cell, ',')) {v.push_back(std::atof(cell.c_str()));}
    if (v.size() < 10) {continue;}
    mr_crab::Observation obs;
    obs.t = v[0];
    obs.dt = v[1];
    obs.x = v[2];
    obs.y = v[3];
    obs.size = v[4];
    obs.flags = static_cast<std::uint32_t>(v[5]);
    if (v.size() >= 14) {
      obs.has_pose = true;
      obs.pose = {v[10], v[11], v[12], v[13]};
    }
    if (first) {
      cur = {v[6], v[7], v[8], v[9]};
      cmd = cur;
      first = false;
    } else {
      const double k = std::min(1.0, obs.dt / 0.08);   // 팔: 마지막 명령으로 1차 지연 (시정수 80 ms)
      for (int j = 0; j < 4; ++j) {cur[j] += (cmd[j] - cur[j]) * k;}
    }
    const mr_crab::Output out = teleop ? tele.step(obs, &cur) : follow.step(obs, &cur);
    if (out.publish) {cmd = out.target;}
    const bool has = teleop ? tele.has_target() : follow.has_target();
    const mr_crab::Joints t = has ? (teleop ? tele.target() : follow.target()) : mr_crab::Joints{};
    const double vp = teleop ? 0.0 : follow.vel_pan();
    const double vt = teleop ? 0.0 : follow.vel_tilt();
    const double vd = teleop ? 0.0 : follow.vel_depth();
    const std::string & note = teleop ? tele.note() : follow.note();
    std::printf("%d,%.10f,%.10f,%.10f,%.10f,%.10f,%.10f,%.10f,%s,%.6f,%.6f\n", out.publish ? 1 : 0,
      t[0], t[1], t[2], t[3], vp, vt, vd, note.c_str(), out.elbow_s, mr_crab::elbow_index(cur[2]));
  }
  return 0;
}
