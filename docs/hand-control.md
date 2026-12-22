# 손으로 움직이기

[README](../README.md)

두 가지 방식이 있습니다. `hand_follow`는 카메라가 팔 끝에 달려 손을 화면 가운데로 따라가고, `hand_teleop`은 고정된 카메라가 본 손의 위치를 팔 자세로 바로 옮깁니다.

## 손 따라가기 (hand_follow)

bringup이 켜진 상태에서 대시보드 터미널(또는 다른 터미널)에서 실행합니다.
```bash
cd ~/mr_crab_ws
./hand_follow.sh --dry-run     # 1) 로봇은 안 움직이고 인식만 확인 (대시보드에 손 뼈대와 중앙 십자가 표시됨)
./hand_follow.sh               # 2) 실제로 팔 제어. 종료는 Ctrl+C (팔은 그 자세 그대로, 홈으로 가지 않음)
```
- 손바닥(손목+손가락 뿌리 5점의 평균)이 화면 중앙에 오도록 **joint1**(좌우), **joint4**(상하 기울기)를 비례제어합니다. 카메라가 팔 끝에 달려 있다고 가정합니다.
- **제스처**(손가락 접힘 기준, 서로 겹치지 않음. 터미널에 `[hand] …`로 알려 주고 화면에 상태가 표시됨)
  - **주먹**(네 손가락 모두 접힘) → 그리퍼 닫기 / **손 펴기**(접힌 손가락 1개 이하) → 그리퍼 열기. 4프레임 연속일 때만 바뀝니다(`--confirm`).
  - **정지**: 중지·약지를 접고 새끼는 펴면(검지는 상관없음) 팔이 그 자리에서 멈추고(`HOLD`), 풀면 다시 따라갑니다. 그리퍼는 그대로입니다.
  - **검지(브링업 자세)**: 검지만 펴고 나머지 셋을 접으면 **브링업 자세**(`ready.json` = bringup이 켜질 때 팔이 가는 자세 `[0, -1.0, 1.0, 0]`, 팔이 펴져 있어 추적을 이어가기 좋음)로 0.35 rad/s로 천천히 이동합니다(`--home-speed`). 접힌 홈 자세로 보내려면 `--pose-file home.json`, 다른 자세는 JSON 파일을 만들어 지정합니다. 큰 동작이라 10프레임 연속일 때만 발동하고(`--home-confirm`), 이동 중에는 추적을 멈추며, 중지·약지를 접으면(정지 제스처) 중단합니다. 도착하면 `자세 도착`이 찍히고, 검지를 풀 때까지 대기하다가 풀면 그 자세에서 다시 추적합니다. 계속 검지를 들고 있어도 다시 출발하지 않습니다. **Ctrl+C로 종료해도 이미 시작된 이동은 계속됩니다.** 충돌 감지는 없으니 팔이 움직이는 경로를 비워 두세요.
- 손이 안 보이면 그리퍼와 팔 모두 그 상태로 멈춥니다.
- **처음에는 반드시 팔 주변을 비우고 `--dry-run` 후, 손을 천천히 움직여 방향을 확인하세요.** 손을 화면 오른쪽/아래로 옮겼을 때 팔이 반대로 돌면 `--pan-sign 1`(기본 -1), `--tilt-sign -1`(기본 1)로 뒤집습니다.
- 주요 옵션: `--gain`(기본 0.8, 클수록 빠름/흔들림), `--max-rate`(0.4 rad/s), `--deadband`(0.06), `--pan-range`(±1.5 rad), `--tilt-min/--tilt-max`(-1.0~1.5), `--no-gripper`, `--confirm`(4). 전체는 `./hand_follow.sh --help`.
- **앞뒤 이동**: 손이 화면에서 차지하는 크기(손바닥 대각선/화면 높이)를 거리 대용으로 씁니다. 시작할 때 손 크기(15프레임 평균)를 기준으로 삼고, 손이 작아지면(멀어지면) 다가가고 커지면(가까워지면) 물러납니다. joint2·3을 평면 역기구학으로 풀어 카메라가 시선 방향으로 평행 이동하고 joint4가 기울기를 보상합니다. 시작하면 먼저 손을 원하는 거리에 두세요(기준이 정해지면 `[hand] 기준 손 크기 …` 출력). 반대로 움직이면 `--depth-sign -1`, 끄려면 `--no-depth`, 기준값을 직접 주려면 `--ref-size`. 안전장치: 허용 오차 18%, 최대 0.06m/s, 한 번의 추적에서 최대 ±0.12m, 끝점·joint4 최소 높이 0.05m, [관절 안전 범위](running.md#관절-안전-범위) 도달 시 그 방향 이동 중단(화면에 `limit: …` 표시). 손을 돌리거나 기울이면 크기가 변해 팔이 조금 움직일 수 있습니다.
- 인식 결과 영상은 `/camera1/image_hand`로 나가고, 대시보드는 이 영상이 오면 자동으로 그것을 보여 줍니다(멈추면 1초 뒤 원래 영상). 대시보드의 슬라이더로 동시에 조작하면 서로 충돌하니 하나만 쓰세요.
- 설치(이미 되어 있음): `pip install --target hand_libs --no-deps mediapipe`, 모델은 `models/hand_landmarker.task` (https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task). 시스템 파이썬은 건드리지 않고 `hand_libs/`에만 설치합니다.

### 손 따라가기에서 로봇이 떨릴 때

- 원인 가르기: 아래를 하나씩 켜 보며 떨림이 사라지는 것을 찾으세요.
  `./hand_follow.sh --no-depth`(앞뒤 이동 끔), `--no-gripper`(그리퍼 끔), `--dry-run`(로봇 명령 끔 — 이때도 떨리면 로봇이 아니라 영상/인식 문제).
- 이미 적용된 완화책: 손 위치·크기에 One Euro 필터(`--smooth`, 기본 1.0Hz, 작을수록 부드럽고 반응은 느림), 속도 명령 가속도 제한(`--accel`, `--depth-accel`), 목표가 실제로 바뀔 때만 명령 전송(`--pub-eps`, `--pub-rate`, `--horizon`; 실측: 10Hz+horizon 0.4s는 명령→실제 지연 650ms에 속도가 톱니 모양(잔물결 57%)이었고, 30Hz+0.05s는 지연 135ms에 잔물결 29%(엔코더 양자화 바닥 ≈18%); 같은 목표를 반복 전송하면 컨트롤러가 매번 측정 잡음에서 궤적을 다시 계산해 제자리에서 떨 수 있음), 앞뒤 허용 오차 18%.
- 그래도 떨리면 20초쯤 `./hand_follow.sh --log /tmp/hand.csv`로 기록한 뒤 `/tmp/hand.csv`를 확인하세요(원시/필터된 손 위치·크기, 속도 명령, 목표·현재 관절값, 명령 전송 여부). 5초마다 터미널에 `명령 N회/5s`도 나옵니다.

## 손 따라가기: C++ 제어 + 팔꿈치 특이점 감속

`hand_follow.py`의 제어 부분(필터, 좌우·상하·앞뒤 이동, 명령 전송)을 C++ 노드 `hand_follow_controller`로 옮기고, 앞뒤 이동에 **팔꿈치 특이점 감속**을 더했습니다. 인식, 제스처, 그리퍼, 자세 이동은 그대로 Python이 맡습니다.

```mermaid
flowchart LR
    CAM["/camera1/image_raw"] --> PY["hand_follow.py --cpp<br/>MediaPipe · 제스처 · 그리퍼 · 자세 이동"]
    PY -- "/hand_follow/observation<br/>[t, dt, x, y, size, flags]" --> CPP["hand_follow_controller (C++)<br/>필터 · 좌우/상하/앞뒤 · 특이점 감속"]
    CPP -- "/hand_follow/controller_state" --> PY
    JS["/joint_states"] --> CPP
    CPP -- "/arm_controller/joint_trajectory" --> ARM["OpenManipulator-X"]
```

**왜 필요한가.** 팔이 쭉 펴지는 자세(joint3 ≈ -1.385 rad)는 joint3 안전 범위(-1.5) **안쪽**에 있는 특이점입니다. 그래서 범위 제한만으로는 막히지 않습니다. 여기서는 joint2·3을 아무리 돌려도 카메라가 더 앞으로 나가지 않습니다. 기존 `hand_follow.py`는 감쇠 최소제곱(DLS)으로 관절 속도가 튀는 것만 막을 뿐, 이 자세로 들어가는 것 자체는 막지 않습니다. `--max-travel`(0.12 m)은 손을 놓칠 때마다 다시 0부터 세므로 막아 주지 못합니다. 로봇 없이 돌려 본 결과(아래 비교 스크립트, 손이 흔들리고 멀어졌다 가까워지며 두 번 놓치는 40초, **기본 설정**)에서 기존 Python은 팔꿈치 지표가 0.0008까지(거의 완전히 펴짐) 내려갔고, C++ 노드는 0.101에서 멈췄습니다.

**무엇을 하나** (특이점 계산은 [singularity_analysis](https://github.com/yoonheon051/singularity_analysis)에서 가져와 OMX에 맞춤. 자세한 출처는 [특이점 계산의 출처](architecture.md#특이점-계산의-출처))
- 팔꿈치 지표 s: joint4 위치 Jacobian의 두 열(joint2, joint3) 사이 각의 sin. 0이면 특이점이고, joint3에만 의존합니다. 평면 팔이라 손목·어깨 특이점은 해당하지 않습니다(joint1은 관절 각도로 바로 돌림).
- s가 감속 구간(`elbow_stop` × `influence_factor` = 0.30, q3 ≈ -0.8 부근)에 들어오면 s가 줄어드는 속도를 b(s)로 제한해, 경계 `elbow_stop`(0.10, q3 ≈ -1.19)에 다가갈수록 앞으로 가는 속도가 0이 됩니다. 앞뒤 이동은 1자유도이므로 **앞으로 가는 속도만 줄이고**, 물러나는 방향과 좌우·상하는 그대로 둡니다. 이산 시간에서 경계를 넘는 걸음은 한 번 더 막습니다.
- 감속이 걸리면 화면에 `(특이점 감속)` 또는 `limit: 특이점(팔꿈치)`이 뜨고, 노드 로그에 한 줄 남습니다.
- 그 밖의 동작(필터, 한계, 전송 조건, 상태 문구)은 `hand_follow.py`와 **같습니다**. 감속을 끄면(`avoid_elbow:=false`) 원본 `control()`과 매 프레임 비트 단위로 같은 명령을 냅니다(아래 비교 스크립트로 확인).

**실행** (bringup이 켜진 상태)
```bash
cd ~/mr_crab_ws
./build_cpp.sh                    # 처음 한 번 (시험까지: ./build_cpp.sh --test)
./hand_follow_cpp.sh --dry-run    # 1) 로봇은 안 움직이고 인식·계산만
./hand_follow_cpp.sh              # 2) 실제 제어. 종료는 Ctrl+C (C++ 노드도 같이 꺼짐)
```
- `hand_follow_cpp.sh`의 인자는 `hand_follow.py`로 갑니다(`--dry-run`, `--topic`, `--pose-file`, `--confirm` 같은 인식·제스처 옵션). 제어 옵션은 C++ 노드 매개변수로 줍니다. 이름은 같고 `-`가 `_`입니다.
  ```bash
  OMX_CTRL_ARGS="-p gain:=1.0 -p pan_sign:=1.0" ./hand_follow_cpp.sh
  OMX_CTRL_ARGS="-p avoid_elbow:=false" ./hand_follow_cpp.sh       # 감속 끄기 (원본과 같은 동작)
  OMX_CTRL_ARGS="-p log:=/tmp/hand.csv" ./hand_follow_cpp.sh       # 기록 (원본 --log 열 + elbow_s)
  ```
- 특이점 감속 매개변수: `avoid_elbow`(true), `elbow_stop`(0.10), `influence_factor`(3.0), `damper_gain`(2.0 1/s, 클수록 경계 가까이까지 빨리 다가감), `escape_gain`(0, 경계 안쪽에서 스스로 벗어나지 않음).
- 기존 `./hand_follow.sh`(Python만)는 그대로 있습니다. hand_teleop도 같은 방식으로 옮겼습니다([손 따라 움직이기: C++ 제어](#손-따라-움직이기-c-제어)).

**시험**
- `colcon test`: 기구학이 Python과 같은지, 지표가 singularity_analysis의 정의와 같은지, 이벤트(정지·자세 이동) 처리, 그리고 손이 계속 멀리 있을 때의 닫힌 루프(감속 없으면 지표 0까지, 있으면 0.10에서 멈추고 손이 가까워지면 다시 물러남)를 확인합니다.
- `python3 cpp/mr_crab_control/test/compare_with_python.py`: 원본 `hand_follow.py`의 `control()`을 그대로 불러(ROS·카메라 없이) 같은 관측을 넣고 C++과 비교합니다.
- CI(`.github/workflows/cpp.yml`)가 ROS 2 Jazzy 컨테이너에서 빌드·시험·비교를 돌립니다.
- **아직 실제 로봇으로는 확인하지 않았습니다.** 처음에는 `--dry-run`으로 화면의 `[C++] …` 상태를 보고, 팔 주변을 비운 뒤 손을 천천히 멀리 해서 팔이 펴지기 전에 `limit: 특이점(팔꿈치)`로 멈추는지 확인하세요.

## 손 따라 움직이기 (hand_teleop, 카메라 고정)

`hand_follow`(카메라가 팔에 달려 손을 화면 중앙에 맞추는 방식)와 달리, 카메라는 **고정**이고 손의 화면 위치를 팔 자세에 직접 대응시킵니다. 카메라 지연이 제어 루프에 들어가지 않아 진동 위험이 작습니다.
```bash
# RealSense 컬러 영상 켜기 (좌우·상하만 쓰면 깊이는 필요 없으므로 끔). 토픽 이름은 ros2 topic list로 확인
ros2 launch realsense2_camera rs_launch.py enable_depth:=false rgb_camera.color_profile:=640x480x30
./hand_teleop.sh --dry-run                       # 1) 인식만 확인 (기본 토픽 /camera/camera/color/image_raw)
./hand_teleop.sh                                 # 2) 실제 제어. C270으로 시험하려면 --topic /camera1/image_raw
```
- 손이 화면 **가운데**면 팔은 기준 자세(`teleop_pose.json`), 손이 **좌우**로 가면 joint1이 회전(화면 끝에서 ±0.8rad, `--yaw-range`. 기준 자세에서 최대 ±1.2rad, `--pan-range`), **위아래**로 가면 끝점 높이가 변합니다(화면 끝에서 ±8cm, `--z-range`). 높이는 평면 역기구학으로 joint2·3을 풀고 joint4가 그리퍼 피치를 그대로 유지합니다. 모든 관절이 같은 비율로 동시에 움직이고(속도 `--max-speed` 0.5rad/s), [관절 안전 범위](running.md#관절-안전-범위)·최소 높이(`--min-height`)를 넘으면 그 범위 안에서 멈춥니다.
- **방향이 반대면**: 손을 오른쪽으로 옮겼을 때 팔이 반대로 가면 `--pan-sign 1`(기본 -1, 카메라가 로봇과 같은 방향을 볼 때), 손을 올렸는데 팔이 내려가면 `--z-sign -1`. 카메라가 로봇을 마주 보는 거울 배치면 `--pan-sign 1`일 가능성이 큽니다.
- 가운데 위치는 `--neutral-x/--neutral-y`, 가운데 허용 범위는 `--deadzone`, 반응성은 `--smooth`(클수록 빠름)로 조절합니다.
- **앞뒤로도 움직이려면** `--depth`를 붙입니다. [앞뒤로도 움직이기](#앞뒤로도-움직이기---depth-realsense) 참고.
- 제스처는 hand_follow와 같습니다: 주먹=그리퍼 닫기, 폄=열기, 중지·약지 접고 새끼 폄=그 자리 정지(풀면 부드럽게 다시 따라감), 검지만 폄=기준 자세로 이동.
- 처음 손을 보면 팔은 현재 자세에서 매핑된 자세로 부드럽게 이동합니다. 손을 가운데 두고 시작하면 움직임이 가장 작습니다. 팔이 움직이는 범위를 비우고, 처음에는 `--dry-run`으로 확인하세요.

### 앞뒤로도 움직이기 (--depth, RealSense)

RealSense의 깊이로 손까지의 실제 거리를 재서, 손이 카메라에서 멀어지거나 가까워지면 팔 끝도 앞뒤로 움직입니다.
```bash
# 깊이를 컬러에 맞춰(align) 내보내게 켠다
ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true enable_sync:=true \
  rgb_camera.color_profile:=640x480x30 depth_module.depth_profile:=640x480x30
ros2 topic hz /camera/camera/aligned_depth_to_color/image_raw   # 깊이가 오는지 확인
./hand_teleop.sh --depth --dry-run      # 1) 화면의 dist 가 실제 거리와 맞는지 확인
./hand_teleop.sh --depth                # 2) 실제 제어. C++ 제어는 ./hand_teleop_cpp.sh --depth
```
- **기준 거리**는 시작할 때 처음 잰 15프레임의 중앙값입니다. 손을 편한 거리에 두고 시작하세요. 직접 정하려면 `--neutral-dist 0.6`(m).
- 손이 기준보다 **15 cm**(`--dist-range`) 멀어지거나 가까워지면 팔 끝이 앞뒤로 **6 cm**(`--x-range`) 움직입니다. 반대로 움직이면 `--x-sign -1`(카메라가 로봇을 마주 볼 때).
- **높이가 먼저입니다.** 손의 위아래로 정한 높이는 지키고, 그 높이에서 갈 수 있는 만큼만 앞뒤로 갑니다. 더 못 가면 화면에 `x … (한계)`가 뜹니다. 손을 맨 아래로 내리면 뒤로는 4 cm쯤까지만 갑니다.
- **거리를 못 재면** 팔은 그 앞뒤 위치를 지키고 화면에 `(no depth)`가 뜹니다. 손바닥 안쪽 12곳의 중앙값을 쓰므로 빈 화소나 배경이 조금 섞이는 것은 괜찮습니다. 0.15~1.5 m 밖은 손으로 보지 않습니다.
- C++ 제어에서는 `--depth`와 `--depth-topic`은 그대로 쓰고, 나머지는 노드 매개변수로 줍니다: `OMX_CTRL_ARGS="-p x_range:=0.08 -p neutral_dist:=0.6" ./hand_teleop_cpp.sh --depth`.
- **팔꿈치 특이점**: 기본 범위에서는 지표가 0.45 아래로 내려가지 않습니다. `x_range`를 크게 하면 Python 판은 팔이 완전히 펴질 수 있으니 C++ 제어를 쓰세요. 지표 0.10 앞에서 멈춥니다.
- 로봇·카메라 없는 시험: `python3 tests/test_hand_depth.py`(만든 깊이 영상으로 거리 재기부터 팔 목표까지), `compare_with_python.py`(Python과 C++ 비교).
- **아직 실제 RealSense와 로봇으로는 확인하지 않았습니다.**

### 손 따라 움직이기: C++ 제어

hand_follow와 같은 방식으로, `hand_teleop.py`의 제어 부분(필터, 화면 위치 → 자세 매핑, 높이 역기구학과 이분 탐색, 같은 비율 속도 제한, 전송)을 C++ 노드 `hand_teleop_controller`로 옮겼습니다. 인식, 제스처, 그리퍼, 기준 자세 이동은 `hand_teleop.py --cpp`가 맡습니다. 기준 자세(`--pose-file`, 기본 `teleop_pose.json`)는 Python이 관측에 실어 보내므로, 검지 제스처의 목표와 C++ 쪽 가운데 자세가 항상 같습니다. 토픽은 `/hand_teleop/observation`, `/hand_teleop/controller_state`입니다.

```bash
./build_cpp.sh                    # 처음 한 번
ros2 launch realsense2_camera rs_launch.py enable_depth:=false rgb_camera.color_profile:=640x480x30
./hand_teleop_cpp.sh --dry-run    # 1) 인식·계산만
./hand_teleop_cpp.sh              # 2) 실제 제어. C270이면 --topic /camera1/image_raw
OMX_CTRL_ARGS="-p z_range:=0.1 -p pan_sign:=1.0" ./hand_teleop_cpp.sh   # 제어 옵션은 노드 매개변수로 (이름은 같고 - 가 _)
```

- **팔꿈치 특이점**: 손 위치를 자세에 바로 대응시키는 방식이라 감속 대신, 팔꿈치 지표가 `elbow_stop`(0.10)보다 작은 역기구학 해를 관절 안전 범위처럼 거릅니다. 그러면 기존 이분 탐색이 경계 앞의 가장 높은 자세를 고르고, 화면에 `(한계: 특이점)`이 뜹니다. 끄려면 `-p avoid_elbow:=false`.
- 기본 범위(`z_range` 0.08)에서는 팔꿈치 지표가 0.63 아래로 내려가지 않아(13 cm에서도 0.31) **원본과 동작이 같습니다**. 범위를 크게 하면 원본도 팔이 완전히 펴집니다. 비교 스크립트의 `z_range 0.25`에서 원본은 지표 0.0000까지, C++은 0.1002에서 멈췄습니다.
- 특이점 한계를 끄면 원본 `control()`과 매 프레임 같은 명령을 냅니다(`z_range` 0.08, 0.13, 0.25 모두 차이 0, `compare_with_python.py`).
- **아직 실제 로봇으로는 확인하지 않았습니다.** 처음에는 `--dry-run`으로 화면의 `[C++] yaw … z …`를 보고, 팔 주변을 비운 뒤 손을 천천히 움직이세요.
