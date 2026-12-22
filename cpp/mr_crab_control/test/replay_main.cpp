// 관측 CSV 를 FollowController / TeleopController 에 차례로 넣고 결과를 CSV 로 내보낸다 (ROS 불필요).
// test/compare_with_python.py 가 원본 hand_follow.py / hand_teleop.py 의 control() 결과와 비교할 때 쓴다.
//
// 사용: replay_follow follow <avoid_elbow 0|1> <max_travel> < input.csv > output.csv
//       replay_follow teleop <avoid_elbow 0|1> <z_range> [x_range]    < input.csv > output.csv
//       replay_follow dance <home.json> <j1> <j2> <j3> <j4>   (시작 자세에서 dance 의 궤적·그리퍼 일정을 출력)
//       replay_follow music <beats.csv> <j1> <j2> <j3> <j4>   (music_dance 의 궤적·그리퍼 일정, 같은 형식 + song_start)
// input.csv : t,dt,x,y,size,flags,c1,c2,c3,c4[,p1,p2,p3,p4[,dist]]
//             c1~c4 는 첫 줄만 씀 (이후 팔은 아래 1차 지연 모델로 움직인다). p1~p4 는 teleop 기준 자세,
//             dist 는 손까지의 거리 (m, 못 쟀으면 0. 있으면 teleop 이 앞뒤로도 움직임)
// output.csv: published,t1,t2,t3,t4,vp,vt,vd,note,elbow_s,cur_elbow_s
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "mr_crab_control/dance_core.hpp"
#include "mr_crab_control/follow_core.hpp"
#include "mr_crab_control/go_home_core.hpp"
#include "mr_crab_control/music_core.hpp"
#include "mr_crab_control/omx_planar.hpp"
#include "mr_crab_control/teleop_core.hpp"

namespace
{
/// 출력: "point,t,j1,j2,j3,j4" 줄들, "grip,t,position" 줄들, "total,t"
void print_plan(const mr_crab::DancePlan & plan)
{
  for (const auto & pt : plan.points) {
    std::printf("point,%.17g,%.17g,%.17g,%.17g,%.17g\n", pt.t, pt.pose[0], pt.pose[1], pt.pose[2], pt.pose[3]);
  }
  for (const auto & g : plan.grips) {std::printf("grip,%.17g,%.17g\n", g.t, g.position);}
  std::printf("total,%.17g\n", plan.total);
}

int print_dance(int argc, char ** argv)
{
  if (argc < 7) {
    std::fprintf(stderr, "사용: replay_follow dance <home.json> <j1> <j2> <j3> <j4>\n");
    return 2;
  }
  mr_crab::PoseList file;
  std::string err;
  if (!mr_crab::load_pose_file(argv[2], file, err)) {
    std::fprintf(stderr, "%s\n", err.c_str());
    return 1;
  }
  mr_crab::Joints home{};
  if (!mr_crab::pose_to_joints(file, home, err)) {
    std::fprintf(stderr, "%s: %s\n", argv[2], err.c_str());
    return 1;
  }
  const mr_crab::Joints start{std::atof(argv[3]), std::atof(argv[4]), std::atof(argv[5]), std::atof(argv[6])};
  print_plan(mr_crab::plan_dance(mr_crab::default_choreography(home), start));
  return 0;
}

int print_music(int argc, char ** argv)
{
  if (argc < 7) {
    std::fprintf(stderr, "사용: replay_follow music <beats.csv> <j1> <j2> <j3> <j4>\n");
    return 2;
  }
  mr_crab::BeatMap bm;
  std::string err;
  if (!mr_crab::load_beat_file(argv[2], bm, err)) {
    std::fprintf(stderr, "%s\n", err.c_str());
    return 1;
  }
  const mr_crab::Joints start{std::atof(argv[3]), std::atof(argv[4]), std::atof(argv[5]), std::atof(argv[6])};
  const auto mp = mr_crab::plan_music_dance(bm, start);
  print_plan(mp.plan);
  std::printf("song_start,%.17g\n", mp.song_start);
  return 0;
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc > 1 && std::strcmp(argv[1], "dance") == 0) {return print_dance(argc, argv);}
  if (argc > 1 && std::strcmp(argv[1], "music") == 0) {return print_music(argc, argv);}
  const bool teleop = argc > 1 && std::strcmp(argv[1], "teleop") == 0;
  const bool avoid = argc > 2 ? std::atoi(argv[2]) != 0 : true;
  mr_crab::Params fp;
  mr_crab::TeleopParams tp;
  fp.avoid_elbow = tp.avoid_elbow = avoid;
  if (argc > 3) {
    if (teleop) {tp.z_range = std::atof(argv[3]);} else {fp.max_travel = std::atof(argv[3]);}
  }
  if (argc > 4 && teleop) {tp.x_range = std::atof(argv[4]);}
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
    if (v.size() >= 15) {
      obs.has_dist = true;
      obs.dist = v[14];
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
