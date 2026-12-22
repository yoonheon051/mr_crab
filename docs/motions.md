# 홈 이동과 춤

[README](../README.md)

## 홈 이동: C++ go_home

`go_home.py`를 C++ 실행 파일 `go_home`으로 옮겼습니다(`cpp/mr_crab_control/src/go_home.cpp`). 순서, 시간 제한, 종료 코드가 같습니다. 가장 많이 움직이는 관절이 0.35 rad/s로 가도록 시간을 정하고 3~20초로 자르며, 0.02 rad 안이면 이미 홈으로 봅니다.

```bash
./build_cpp.sh                                    # 처음 한 번
ros2 run mr_crab_control go_home home.json        # 홈으로 이동 (다른 자세 파일도 됨)
ros2 run mr_crab_control go_home home.json --ros-args -p max_speed:=0.2   # 더 천천히
GO_HOME_CPP=1 ./bringup.sh                        # bringup 종료 때 C++ go_home 으로 홈 이동
```

| 종료 코드 | 뜻 |
|---|---|
| 0 | 완료, 또는 이미 홈 |
| 1 | `/joint_states` 또는 arm_controller 액션 서버 없음, 자세 파일 오류 |
| 2 | 목표 거부 |
| 3 | 시간 안에 끝나지 않음 |
| 4 | 컨트롤러가 실패를 알림 (`error_code` ≠ 0, 또는 목표가 취소·중단됨) |
| 130 | Ctrl+C·종료 신호로 중단 |

- `stop.sh`는 이 코드가 0일 때만 "전원을 꺼도 됩니다"를 띄웁니다. `go_home.py`와 달리 컨트롤러가 목표를 취소·중단했는데 `error_code`가 0인 경우도 실패(4)로 봅니다.
- bringup의 종료 경로는 안전과 직결되므로 **기본은 계속 `go_home.py`** 입니다. `GO_HOME_CPP=1`을 주고, 빌드돼 있을 때만 C++ 판을 씁니다(없으면 `go_home.py`로 돌아갑니다).
- 이동 시간·홈 판정은 `go_home.py` 공식과 무작위 자세 5000개에서 같고, 자세 파일 읽기와 함께 단위 테스트에 있습니다. **아직 실제 로봇으로는 확인하지 않았습니다.**

## 댄스: C++ dance

`dance.py`를 C++ 실행 파일 `dance`로 옮겼습니다(`cpp/mr_crab_control/src/dance.cpp`, 안무는 `src/dance_core.cpp`). 안무, 속도(1.2 rad/s, 구간 최소 0.7초), 그리퍼 시각과 값, 순서, 시간 제한이 같습니다.

```bash
./build_cpp.sh                                    # 처음 한 번
ros2 run mr_crab_control dance home.json          # 춤 후 home.json 자세로 복귀
ros2 run mr_crab_control dance home.json --ros-args -p max_speed:=0.8   # 더 천천히
```

- 종료 코드는 go_home과 같습니다(0 완료, 1 준비 안 됨, 2 거부, 3 시간 초과, 4 컨트롤러 실패, 130 중단). `dance.py`는 컨트롤러가 실패를 알려도 0으로 끝나지만, C++ 판은 4로 끝납니다.
- Ctrl+C로 끝내도 이미 보낸 궤적은 컨트롤러가 끝까지 실행합니다(`dance.py`와 같음). 그리퍼 명령만 더 나가지 않습니다.
- 원본 `dance.py`를 가짜 rclpy로 끝까지 돌려 보낸 궤적과 그리퍼 일정을 잡고, C++ 결과와 시작 자세 3가지에서 비교했습니다. 궤적 시각(sec/nanosec), 자세, 그리퍼 시각·값이 모두 같습니다(`compare_with_python.py`). **아직 실제 로봇으로는 확인하지 않았습니다.**

## 음악에 맞춰 춤추기 (music_dance)

음악을 분석해 박자와 곡의 세기에 맞춰 팔이 춤추고, 박마다 그리퍼를 닫고 엽니다. [cheolpuduck](https://github.com/yoonheon051/cheolpuduck)(microduck 음악 춤)의 분석(`music.py`)과 안무(`choreo.py` Dancer) 방식을 OMX 4축에 옮겼습니다.

```mermaid
flowchart LR
    S["song.mp3"] --> B["music_beats.py<br/>librosa: 비트 · 세기"]
    B -- "song.beats.csv" --> M["music_dance (C++)<br/>안무 · 궤적 · 그리퍼 일정"]
    M -- "follow_joint_trajectory (궤적 1개)" --> A["arm_controller"]
    M -- "gripper_cmd (박마다)" --> G["gripper_controller"]
    M -- "곡 시각 0 에 맞춰" --> F["ffplay (소리)"]
```

```bash
./build_cpp.sh                                            # 처음 한 번
# 곡 분석에는 librosa 가 필요합니다 (Ubuntu 24.04 는 venv 에 설치 권장). 메트로놈은 불필요
python3 music_beats.py song.mp3 > song.beats.csv          # 곡 분석
ros2 run mr_crab_control music_dance song.beats.csv       # 춤 (소리는 ffplay, sudo apt install ffmpeg)

python3 music_beats.py --bpm 120 --seconds 30 > metro.csv # librosa 없이 메트로놈으로 시험
ros2 run mr_crab_control music_dance metro.csv
```

**안무** (기준 자세는 dance의 READY `[0, -0.8, 0.8, 0.3]`). 곡의 세기(0~1)에 따라 동작이 층층이 더해집니다(cheolpuduck과 같은 가중치).

| 층 | 켜지는 세기 | 관절 | 주기 |
|---|---|---|---|
| 끄덕이기 | 항상 (0.4 + 0.6 × 세기) | joint4 | 1박 |
| 좌우 흔들기 | 0.25 → 0.6 | joint1 | 4박 (1박 왼쪽, 3박 오른쪽) |
| 바운스 | 0.5 → 0.85 | joint3 (joint4가 절반 보상) | 2박 |
| 그리퍼 | 춤이 반 이상 들어왔을 때 | 닫기·열기 번갈아 | 1박 (0.4초보다 빠르면 2박) |

- 첫 비트 1초 전부터 서서히 들어가고, 곡 끝 2초 전부터 서서히 멈춥니다. 140 BPM보다 빠른 곡은 한 박 걸러 춥니다(half-time).
- **속도**: 각 층의 진폭을 템포에 맞춰 줄이고, 점마다 관절 변화량도 한 번 더 잘라 모든 관절이 `max_speed`(1.5 rad/s) 이하로 움직입니다. 모든 자세가 [관절 안전 범위](running.md#관절-안전-범위) 안이고 팔꿈치 특이점에서 멉니다(joint3 > 0).
- 매개변수: `amp`(0.6, 동작 크기 0~1), `max_speed`(1.5), `latency`(0.1초, 음악을 튼 뒤 소리가 나기까지. 소리가 늦게 들리면 키움), `mute`(false), `gripper`(true).
- 곡이 길어서 dance와 달리 **Ctrl+C를 누르면 궤적을 취소해 그 자리에서 멈추고** 음악도 끕니다(130으로 종료). 끝나면 기준 자세에서 멈추고, 홈으로 가려면 `go_home`을 이어서 실행하세요. 종료 코드는 dance와 같습니다.
- 확인: `music_beats.py`의 분석 시험(cheolpuduck 시험을 옮김, numpy가 있으면 numpy 구현과 값 비교), C++ 단위 시험(박자 파일, 층, 70~140 BPM·비트 흔들림에서 속도·범위·그리퍼), `compare_with_python.py`(Python이 쓴 박자 파일 → C++ 궤적, 96/128/170 BPM). **실제 로봇·시뮬레이션에서는 아직 돌려 보지 않았습니다.** [`./sim.sh`](running.md#로봇-없이-시뮬레이션으로-실행하기)로 RViz에서 먼저 보는 것을 권합니다.
