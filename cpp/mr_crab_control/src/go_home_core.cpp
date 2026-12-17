#include "mr_crab_control/go_home_core.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>

namespace mr_crab
{

namespace
{
struct Cursor
{
  const std::string & s;
  size_t i = 0;

  void ws()
  {
    while (i < s.size() && std::isspace(static_cast<unsigned char>(s[i]))) {++i;}
  }
  bool eat(char c)
  {
    ws();
    if (i < s.size() && s[i] == c) {
      ++i;
      return true;
    }
    return false;
  }
};
}  // namespace

bool parse_pose_json(const std::string & text, PoseList & out, std::string & err)
{
  out.clear();
  Cursor c{text};
  if (!c.eat('{')) {
    err = "'{' 로 시작해야 합니다";
    return false;
  }
  if (c.eat('}')) {
    err = "관절이 없습니다";
    return false;
  }
  do {
    if (!c.eat('"')) {
      err = "관절 이름(문자열)이 와야 합니다";
      return false;
    }
    const size_t end = text.find('"', c.i);
    if (end == std::string::npos) {
      err = "관절 이름의 따옴표가 닫히지 않았습니다";
      return false;
    }
    std::string name = text.substr(c.i, end - c.i);
    c.i = end + 1;
    if (!c.eat(':')) {
      err = "'" + name + "' 뒤에 ':' 가 없습니다";
      return false;
    }
    c.ws();
    const char * begin = text.c_str() + c.i;
    char * stop = nullptr;
    const double v = std::strtod(begin, &stop);
    if (stop == begin || !std::isfinite(v)) {
      err = "'" + name + "' 의 값이 숫자가 아닙니다";
      return false;
    }
    c.i += static_cast<size_t>(stop - begin);
    for (const auto & kv : out) {
      if (kv.first == name) {
        err = "'" + name + "' 가 두 번 나옵니다";
        return false;
      }
    }
    out.emplace_back(std::move(name), v);
  } while (c.eat(','));
  if (!c.eat('}')) {
    err = "'}' 로 끝나야 합니다";
    return false;
  }
  c.ws();
  if (c.i != text.size()) {
    err = "'}' 뒤에 다른 내용이 있습니다";
    return false;
  }
  return true;
}

bool load_pose_file(const std::string & path, PoseList & out, std::string & err)
{
  std::ifstream f(path);
  if (!f) {
    err = "파일을 열 수 없습니다: " + path;
    return false;
  }
  std::stringstream ss;
  ss << f.rdbuf();
  if (!parse_pose_json(ss.str(), out, err)) {
    err = path + ": " + err;
    return false;
  }
  return true;
}

bool has_all_joints(const PoseList & pose, const std::map<std::string, double> & state)
{
  return std::all_of(pose.begin(), pose.end(), [&](const auto & kv) {return state.count(kv.first) > 0;});
}

bool pose_to_joints(const PoseList & pose, Joints & out, std::string & err)
{
  for (int j = 0; j < 4; ++j) {
    const auto it = std::find_if(pose.begin(), pose.end(), [&](const auto & kv) {return kv.first == kArmJoints[j];});
    if (it == pose.end()) {
      err = std::string(kArmJoints[j]) + " 가 없습니다";
      return false;
    }
    out[j] = it->second;
  }
  return true;
}

HomePlan plan_home(const PoseList & pose, const std::map<std::string, double> & state, const HomeParams & p)
{
  HomePlan plan;
  for (const auto & kv : pose) {
    const auto it = state.find(kv.first);
    if (it != state.end()) {plan.delta = std::max(plan.delta, std::fabs(kv.second - it->second));}
  }
  plan.duration = std::min(std::max(plan.delta / p.max_speed, p.min_time), p.max_time);
  plan.already_home = plan.delta < p.tolerance;
  return plan;
}

}  // namespace mr_crab
