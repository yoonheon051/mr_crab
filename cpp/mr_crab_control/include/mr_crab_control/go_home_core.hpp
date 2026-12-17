// go_home 의 계산 부분 (ROS 와 무관): 자세 파일 읽기, 이동 시간 정하기.
// go_home.py 와 같은 규칙: 가장 많이 움직이는 관절이 max_speed 로 가도록 시간을 정하고 [min_time, max_time] 으로 자른다.
// 최대 변위가 0.02 rad 보다 작으면 이미 홈으로 본다.
#pragma once

#include <map>
#include <string>
#include <utility>
#include <vector>

#include "mr_crab_control/omx_planar.hpp"

namespace mr_crab
{

/// {"joint1": 0.04, "joint2": -2.05, ...} 같은 평평한 JSON 객체 (키: 문자열, 값: 숫자). 파일에 적힌 순서를 지킨다
using PoseList = std::vector<std::pair<std::string, double>>;

/// 성공하면 true. 실패하면 err 에 이유. 중첩 객체·배열·문자열 값은 받지 않는다 (home.json 형식만)
bool parse_pose_json(const std::string & text, PoseList & out, std::string & err);

/// 파일을 읽어 parse_pose_json
bool load_pose_file(const std::string & path, PoseList & out, std::string & err);

struct HomeParams
{
  double max_speed = 0.35;   // rad/s, 가장 많이 움직이는 관절 기준
  double min_time = 3.0;
  double max_time = 20.0;
  double tolerance = 0.02;   // rad, 이보다 덜 떨어져 있으면 이미 홈
};

struct HomePlan
{
  double delta = 0;          // 최대 변위 (rad)
  double duration = 0;       // 이동 시간 (s)
  bool already_home = false;
};

/// state 에 pose 의 관절이 모두 있어야 한다 (없으면 그 관절은 변위 0 으로 본다 — 호출 전에 확인할 것)
HomePlan plan_home(const PoseList & pose, const std::map<std::string, double> & state, const HomeParams & p = {});

/// state 에 pose 의 모든 관절이 있는지
bool has_all_joints(const PoseList & pose, const std::map<std::string, double> & state);

/// pose 에서 joint1~4 를 꺼낸다. 하나라도 없으면 false 와 err ("joint3 가 없습니다")
bool pose_to_joints(const PoseList & pose, Joints & out, std::string & err);

}  // namespace mr_crab
