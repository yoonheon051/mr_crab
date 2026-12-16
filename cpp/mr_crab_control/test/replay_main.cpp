// 관측 CSV 를 FollowController 에 차례로 넣고 결과를 CSV 로 내보낸다 (ROS 불필요).
// test/compare_with_python.py 가 원본 hand_follow.py 의 control() 결과와 비교할 때 쓴다.
//
// 사용: replay_follow <avoid_elbow 0|1> <max_travel> < input.csv > output.csv
// input.csv : t,dt,x,y,size,flags,c1,c2,c3,c4  (c1~c4 는 첫 줄만 씀: 이후 팔은 아래 1차 지연 모델로 움직인다)
// output.csv: published,t1,t2,t3,t4,vp,vt,vd,note,elbow_s,cur_elbow_s
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "mr_crab_control/follow_core.hpp"
#include "mr_crab_control/omx_planar.hpp"

int main(int argc, char ** argv)
{
  mr_crab::Params p;
  p.avoid_elbow = argc > 1 ? std::atoi(argv[1]) != 0 : true;
  p.max_travel = argc > 2 ? std::atof(argv[2]) : 0.12;
  mr_crab::FollowController ctrl(p);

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
    if (first) {
      cur = {v[6], v[7], v[8], v[9]};
      cmd = cur;
      first = false;
    } else {
      const double k = std::min(1.0, obs.dt / 0.08);   // 팔: 마지막 명령으로 1차 지연 (시정수 80 ms)
      for (int j = 0; j < 4; ++j) {cur[j] += (cmd[j] - cur[j]) * k;}
    }
    const mr_crab::Output out = ctrl.step(obs, &cur);
    if (out.publish) {cmd = out.target;}
    const auto & t = ctrl.target();
    std::printf("%d,%.10f,%.10f,%.10f,%.10f,%.10f,%.10f,%.10f,%s,%.6f,%.6f\n", out.publish ? 1 : 0,
      ctrl.has_target() ? t[0] : 0.0, ctrl.has_target() ? t[1] : 0.0, ctrl.has_target() ? t[2] : 0.0,
      ctrl.has_target() ? t[3] : 0.0, ctrl.vel_pan(), ctrl.vel_tilt(), ctrl.vel_depth(), ctrl.note().c_str(),
      out.elbow_s, mr_crab::elbow_index(cur[2]));
  }
  return 0;
}
