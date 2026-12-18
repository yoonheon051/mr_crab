// 음악 춤의 계산 부분 (ROS 와 무관): 박자 파일 읽기, 박자 위상·세기, 안무, 궤적·그리퍼 일정 만들기.
//
// 안무 방식은 cheolpuduck(https://github.com/yoonheon051/cheolpuduck)의 choreo.py Dancer 를 OMX 4축에 옮긴 것이다.
// 곡의 세기(0~1)에 따라 동작이 층층이 더해진다:
//   - 끄덕이기 (항상, 0.4 + 0.6·세기)  : joint4 를 매 박 까딱 (1박 주기)
//   - 흔들기   (세기 0.25 → 0.6 에서 켜짐): joint1 을 좌우로 (4박 주기, 1박에 왼쪽 3박에 오른쪽)
//   - 바운스   (세기 0.5 → 0.85 에서 켜짐): joint3 으로 팔을 위아래로 (2박 주기), joint4 가 그리퍼 각도를 일부 보상
//   - 그리퍼   : 박마다 닫고 열기 (박 간격이 min_grip_interval 보다 짧으면 두 박에 한 번)
// 곡 시작 1초 전부터 서서히 들어가고(fade in), 끝나기 2초 전부터 서서히 멈춘다(fade out). cheolpuduck dance.py 와 같음.
//
// 속도: 각 동작의 진폭을 템포에 맞춰 줄여 사인파의 최고 관절 속도가 max_speed 를 넘지 않게 하고, 세기가 갑자기
// 바뀔 때를 위해 점마다 관절 변화량도 max_speed 로 한 번 더 자른다. 그래서 궤적의 관절 속도는 항상 max_speed 이하.
// 기준 자세는 dance 의 READY [0, -0.8, 0.8, 0.3]. 모든 자세가 관절 안전 범위 안, 팔꿈치 특이점에서 멀다(q3 > 0).
#pragma once

#include <string>
#include <vector>

#include "mr_crab_control/dance_core.hpp"

namespace mr_crab
{

/// music_beats.py 가 쓰는 박자 지도
struct BeatMap
{
  std::string audio;              // 음악 파일 경로 (메트로놈이면 비어 있음)
  double tempo = 120;             // BPM (half-time 적용 후)
  double duration = 0;            // 곡 길이 (s)
  bool half_time = false;
  std::vector<double> beats;      // 비트 시각 (s), 오름차순
  std::vector<double> energy_t;   // 세기 곡선 시각 (s), 오름차순
  std::vector<double> energy;     // 세기 0~1

  /// 시각 t 의 연속 박자 위상: 첫 비트에서 0, 다음 비트에서 1 … 앞뒤는 가장 가까운 비트 간격으로 외삽
  double beat_at(double t) const;
  /// 시각 t 의 세기 (선형 보간, 범위 밖은 끝값)
  double energy_at(double t) const;
};

/// 박자 파일 읽기. 실패하면 false 와 err
bool parse_beat_file(const std::string & text, BeatMap & out, std::string & err);
bool load_beat_file(const std::string & path, BeatMap & out, std::string & err);

struct MusicDanceParams
{
  double amp = 0.6;                 // 0~1, 모든 동작 크기 (cheolpuduck --amp 와 같은 기본값)
  double max_speed = 1.5;           // rad/s, 동작 하나의 사인파 최고 속도 상한
  double approach_speed = 0.6;      // rad/s, 시작 자세 → 기준 자세 이동 (최소 approach_min 초)
  double approach_min = 1.5;
  double sample_dt = 0.05;          // 궤적 점 간격 (s)
  double min_grip_interval = 0.4;   // 그리퍼 명령 최소 간격 (s)
  bool gripper = true;
};

/// 기준 자세 (dance 의 READY)
constexpr Joints kMusicBase{0.0, -0.8, 0.8, 0.3};

/// 박자 위상·세기·게인 → 자세. 게인 0 이면 기준 자세
struct MusicDancer
{
  /// 템포(BPM)에 맞춰 진폭 상한을 정한다
  MusicDancer(const MusicDanceParams & p, double tempo);
  Joints pose(double beat, double energy, double gain) const;
  /// 세기 → (끄덕, 흔들기, 바운스) 가중치 0~1 (cheolpuduck Dancer.layers 와 같음)
  static void layers(double energy, double & nod, double & sway, double & bounce);

  double nod_amp;      // joint4 (rad)
  double sway_amp;     // joint1 (rad)
  double bounce_amp;   // joint3 (rad)
};

/// 시작 자세 → 기준 자세로 이동(approach) 후, 곡 시각 0 이 lead_in 초에 오게 궤적을 만든다.
/// 곡이 끝나면 기준 자세에서 멈춘다(속도 제한 때문에 곡 끝보다 조금 늦을 수 있음). 그리퍼 시각도 같은 시계(궤적 시작 기준).
struct MusicPlan
{
  DancePlan plan;        // points / grips / total
  double song_start = 0; // 궤적 시작 후 몇 초에 곡 시각 0 이 오는지 (음악 재생을 이 시각에 맞춘다)
};

MusicPlan plan_music_dance(const BeatMap & bm, const Joints & start, const MusicDanceParams & p = {});

/// 궤적에서 인접한 두 점 사이 최고 관절 속도 (rad/s). 시험·확인용
double max_joint_speed(const DancePlan & plan, const Joints & start);

}  // namespace mr_crab
