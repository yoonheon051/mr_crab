#include "mr_crab_control/music_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>

namespace mr_crab
{

namespace
{

double clamp01(double x) {return std::min(std::max(x, 0.0), 1.0);}

double smoothstep(double lo, double hi, double x)
{
  const double t = clamp01((x - lo) / (hi - lo));
  return t * t * (3 - 2 * t);
}

bool to_double(const std::string & s, double & v)
{
  const char * b = s.c_str();
  char * e = nullptr;
  v = std::strtod(b, &e);
  return e != b && *e == '\0' && std::isfinite(v);
}

std::vector<std::string> split(const std::string & line)
{
  std::vector<std::string> out;
  std::string cell;
  std::stringstream ss(line);
  while (std::getline(ss, cell, ',')) {out.push_back(cell);}
  if (!line.empty() && line.back() == ',') {out.emplace_back();}
  return out;
}
}  // namespace

double BeatMap::beat_at(double t) const
{
  const auto & b = beats;
  if (b.size() < 2) {return t * tempo / 60.0;}
  if (t <= b[0]) {return (t - b[0]) / (b[1] - b[0]);}
  const size_t n = b.size();
  if (t >= b[n - 1]) {return static_cast<double>(n - 1) + (t - b[n - 1]) / (b[n - 1] - b[n - 2]);}
  const size_t i = static_cast<size_t>(std::upper_bound(b.begin(), b.end(), t) - b.begin()) - 1;
  return static_cast<double>(i) + (t - b[i]) / (b[i + 1] - b[i]);
}

double BeatMap::energy_at(double t) const
{
  if (energy_t.empty()) {return 0.0;}
  if (t <= energy_t.front()) {return energy.front();}
  if (t >= energy_t.back()) {return energy.back();}
  const size_t i = static_cast<size_t>(std::upper_bound(energy_t.begin(), energy_t.end(), t) - energy_t.begin()) - 1;
  const double span = energy_t[i + 1] - energy_t[i];
  const double w = span > 0 ? (t - energy_t[i]) / span : 0.0;
  return energy[i] + (energy[i + 1] - energy[i]) * w;
}

bool parse_beat_file(const std::string & text, BeatMap & out, std::string & err)
{
  out = BeatMap{};
  bool have_tempo = false, have_duration = false;
  std::stringstream ss(text);
  std::string line;
  int no = 0;
  while (std::getline(ss, line)) {
    ++no;
    if (!line.empty() && line.back() == '\r') {line.pop_back();}
    if (line.empty() || line[0] == '#') {continue;}
    const auto c = split(line);
    const std::string where = "줄 " + std::to_string(no) + ": ";
    double a = 0, b = 0;
    if (c[0] == "audio" && c.size() == 2 && !c[1].empty()) {
      out.audio = c[1];
    } else if (c[0] == "tempo" && c.size() == 2 && to_double(c[1], a) && a > 0) {
      out.tempo = a;
      have_tempo = true;
    } else if (c[0] == "duration" && c.size() == 2 && to_double(c[1], a) && a > 0) {
      out.duration = a;
      have_duration = true;
    } else if (c[0] == "half_time" && c.size() == 2 && (c[1] == "0" || c[1] == "1")) {
      out.half_time = c[1] == "1";
    } else if (c[0] == "beat" && c.size() == 2 && to_double(c[1], a)) {
      if (!out.beats.empty() && a <= out.beats.back()) {
        err = where + "비트 시각이 오름차순이 아닙니다";
        return false;
      }
      out.beats.push_back(a);
    } else if (c[0] == "energy" && c.size() == 3 && to_double(c[1], a) && to_double(c[2], b)) {
      if (!out.energy_t.empty() && a <= out.energy_t.back()) {
        err = where + "세기 시각이 오름차순이 아닙니다";
        return false;
      }
      out.energy_t.push_back(a);
      out.energy.push_back(clamp01(b));
    } else {
      err = where + "알 수 없는 줄입니다: " + line;
      return false;
    }
  }
  if (!have_tempo || !have_duration) {
    err = "tempo 와 duration 이 있어야 합니다";
    return false;
  }
  if (out.beats.size() < 2) {
    err = "비트가 2개 이상 있어야 합니다";
    return false;
  }
  return true;
}

bool load_beat_file(const std::string & path, BeatMap & out, std::string & err)
{
  std::ifstream f(path);
  if (!f) {
    err = "파일을 열 수 없습니다: " + path;
    return false;
  }
  std::stringstream ss;
  ss << f.rdbuf();
  if (!parse_beat_file(ss.str(), out, err)) {
    err = path + ": " + err;
    return false;
  }
  return true;
}

void MusicDancer::layers(double energy, double & nod, double & sway, double & bounce)
{
  const double e = clamp01(energy);
  nod = 0.4 + 0.6 * e;
  sway = smoothstep(0.25, 0.6, e);
  bounce = smoothstep(0.5, 0.85, e);
}

MusicDancer::MusicDancer(const MusicDanceParams & p, double tempo)
{
  const double a = clamp01(p.amp);
  const double f = tempo / 60.0;   // 초당 박 수
  const double w_nod = 2 * kPi * f, w_sway = kPi / 2 * f, w_bounce = kPi * f;
  // 진폭 A, 각속도 ω 인 사인파의 최고 속도는 Aω. 이것이 max_speed 를 넘지 않게 자른다
  bounce_amp = std::min(0.3 * a, p.max_speed / w_bounce);
  sway_amp = std::min(0.8 * a, p.max_speed / w_sway);
  // joint4 는 끄덕이기 + 바운스 보상(바운스의 절반)이 더해지므로 남은 몫만 쓴다
  nod_amp = std::max(0.0, std::min(0.5 * a, (p.max_speed - 0.5 * bounce_amp * w_bounce) / w_nod));
}

Joints MusicDancer::pose(double beat, double energy, double gain) const
{
  double nod, sway, bounce;
  layers(energy, nod, sway, bounce);
  const double g = clamp01(gain);
  const double nod_v = nod_amp * nod * g * std::sin(2 * kPi * beat);
  const double sway_v = sway_amp * sway * g * std::sin(kPi * beat / 2);
  const double bounce_v = bounce_amp * bounce * g * std::sin(kPi * beat);
  Joints q = kMusicBase;
  q[0] += sway_v;
  q[2] += bounce_v;                    // joint3 + : 팔이 내려감
  q[3] += nod_v - 0.5 * bounce_v;      // 그리퍼 각도를 절반쯤 보상
  return q;
}

MusicPlan plan_music_dance(const BeatMap & bm, const Joints & start, const MusicDanceParams & p)
{
  MusicPlan mp;
  DancePlan & plan = mp.plan;
  // 1. 시작 자세 → 기준 자세
  double big = 0;
  for (int j = 0; j < 4; ++j) {big = std::max(big, std::fabs(kMusicBase[j] - start[j]));}
  const double approach = std::max(big / p.approach_speed, p.approach_min);
  plan.points.push_back({kMusicBase, approach});

  // 2. 곡: 첫 비트 1초 전부터 들어가고, 끝나기 2초 전부터 멈춘다
  const double first = bm.beats.front();
  const double t0 = std::min(0.0, first - 1.0);
  mp.song_start = approach - t0;
  const auto gain = [&](double t) {
      return std::min(clamp01((t - (first - 1.0)) / 1.0), clamp01((bm.duration - t) / 2.0));
    };
  const MusicDancer dancer(p, bm.tempo);
  // 사인파 진폭은 템포로 이미 줄였지만, 세기가 갑자기 커지거나 비트 간격이 흔들리면 순간 속도가 넘을 수 있다.
  // 그래서 점마다 관절 변화량을 max_speed · Δt 로 한 번 더 자른다 (평소에는 걸리지 않음)
  Joints prev = kMusicBase;
  double prev_t = approach;
  const auto push_limited = [&](const Joints & want, double t_abs) {
      const double step = p.max_speed * (t_abs - prev_t);
      for (int j = 0; j < 4; ++j) {prev[j] += clamp(want[j] - prev[j], -step, step);}
      plan.points.push_back({prev, t_abs});
      prev_t = t_abs;
    };
  const int n = static_cast<int>(std::ceil((bm.duration - t0) / p.sample_dt));
  for (int k = 1; k <= n; ++k) {
    const double t = std::min(t0 + k * p.sample_dt, bm.duration);
    push_limited(dancer.pose(bm.beat_at(t), bm.energy_at(t), gain(t)), mp.song_start + t);
  }
  // 속도 제한 때문에 기준 자세에 덜 돌아왔으면 마저 돌아간다
  while (prev != kMusicBase) {push_limited(kMusicBase, prev_t + p.sample_dt);}

  // 3. 그리퍼: 박마다 닫고 열기 (춤이 충분히 들어와 있을 때만). 너무 빠르면 두 박에 한 번
  if (p.gripper) {
    std::vector<double> gaps;
    for (size_t i = 1; i < bm.beats.size(); ++i) {gaps.push_back(bm.beats[i] - bm.beats[i - 1]);}
    std::nth_element(gaps.begin(), gaps.begin() + gaps.size() / 2, gaps.end());
    const double gap = gaps[gaps.size() / 2];
    const size_t stride = gap >= p.min_grip_interval ? 1 : static_cast<size_t>(std::ceil(p.min_grip_interval / gap));
    bool closed = false;
    double last = -1e9;
    for (size_t i = 0; i < bm.beats.size(); i += stride) {
      const double b = bm.beats[i];
      if (gain(b) < 0.5 || b - last < p.min_grip_interval - 1e-9) {continue;}
      closed = !closed;
      plan.grips.push_back({mp.song_start + b, closed ? kGripClose : kGripOpen});
      last = b;
    }
    if (closed) {plan.grips.push_back({mp.song_start + bm.duration, kGripOpen});}   // 끝나면 열어 둔다
  }
  plan.total = plan.points.back().t;
  return mp;
}

double max_joint_speed(const DancePlan & plan, const Joints & start)
{
  double v = 0, prev_t = 0;
  Joints prev = start;
  for (const auto & pt : plan.points) {
    const double dt = pt.t - prev_t;
    if (dt > 0) {
      for (int j = 0; j < 4; ++j) {v = std::max(v, std::fabs(pt.pose[j] - prev[j]) / dt);}
    }
    prev = pt.pose;
    prev_t = pt.t;
  }
  return v;
}

}  // namespace mr_crab
