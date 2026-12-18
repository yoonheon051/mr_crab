# mr_crab (OpenManipulator-X)

OpenManipulator-X를 ROS 2 Jazzy에서 켜고, 끄고, 움직이는 스크립트 모음입니다.

## 파일

| 파일 | 설명 |
|---|---|
| `fastdds_shm.xml` | FastDDS 공유메모리 세그먼트를 키운 설정 (env.sh가 적용). 카메라 영상 프레임 유실 방지 |
| `env.sh` | ROS 2 환경 설정 (Jazzy, FastDDS, 로컬호스트 디스커버리, 포트 `/dev/ttyACM0`). `.bashrc`는 건드리지 않음 |
| `bringup.sh` | 하드웨어 bringup. 종료 시 홈 자세로 이동한 뒤 종료 |
| `sim.sh` | 로봇 없이 시뮬레이션 bringup (가짜 하드웨어 + RViz + 대시보드). [아래](#로봇-없이-시뮬레이션으로-실행하기) |
| `dashboard.py` / `dashboard.html` / `dashboard_rc.sh` | 웹 대시보드(관절 각도 + 카메라 영상 + 터미널). bringup이 자동으로 띄움 |
| `hand_follow.sh` / `hand_follow.py` | 손 따라가기: 손바닥이 카메라 중앙에 오도록 관절을 움직이고, 주먹이면 그리퍼를 닫음 |
| `hand_follow_cpp.sh` / `cpp/mr_crab_control/` | 손 따라가기의 제어 부분을 C++ 노드(`hand_follow_controller`)로 돌림. 팔꿈치 특이점 앞에서 앞뒤 이동을 멈춤. [아래](#손-따라가기-c-제어--팔꿈치-특이점-감속) 참고 |
| `build_cpp.sh` | C++ 패키지 빌드 (`--test`면 시험까지). `env.sh`가 빌드 결과(`install/`)를 자동으로 source |
| `hand_teleop.sh` / `hand_teleop.py` | 손 따라 움직이기(참참참): **고정된 카메라**로 손의 좌우/상하 위치를 보고 로봇팔이 같이 좌우/상하로 움직임 |
| `hand_teleop_cpp.sh` | 손 따라 움직이기의 제어 부분을 C++ 노드(`hand_teleop_controller`)로 돌림. 팔꿈치 특이점 앞의 높이까지만 씀. [아래](#손-따라-움직이기-c-제어) 참고 |
| `teleop_pose.json` | 텔레오퍼레이션 기준 자세(손이 화면 가운데일 때). 위아래 ±13cm 범위가 대칭이 되도록 고른 자세 |
| `rc100_teleop.sh` / `cpp/mr_crab_control/src/rc100_teleop.cpp` | **RC-100 조종기**로 팔 움직이기 (BT-410 + USB-시리얼 어댑터). [아래](#rc-100-조종기로-움직이기-rc100_teleop) 참고 |
| `stop.sh` | 다른 터미널에서 bringup을 안전하게 종료 |
| `go_home.py` | 팔 4축을 `home.json` 자세로 이동 (그리퍼는 그대로). C++ 판은 `go_home`([아래](#홈-이동-c-go_home)) |
| `home.json` | 홈 자세 (joint1~4, rad) |
| `ready.json` | 브링업 자세 (bringup이 켜질 때 팔이 가는 자세). 손 따라가기의 검지 제스처 목표 |
| `dance.py` | 춤 동작 실행 후 홈 자세로 복귀. C++ 판은 `dance`([아래](#댄스-c-dance)) |
| `music_beats.py` / `music_dance` | 음악 박자·세기에 맞춰 춤추기. 곡 분석은 Python(librosa), 안무·실행은 C++. [아래](#음악에-맞춰-춤추기-music_dance) |
| `moveit.sh` | MoveIt 실행 (bringup이 켜진 상태에서) |
| `gripper_reboot.sh` | 그리퍼 모터 재부팅 (bringup은 꺼 둔 상태에서) |
| `_run.sh` | 공통부: `dialout` 그룹이 셸에 없으면 `sg`로 다시 실행하고(시뮬레이션은 건너뜀) `env.sh`를 source |
| `models/hand_landmarker.task` | 손 인식 모델 (MediaPipe). hand_follow·hand_teleop이 씀 |

## 동작 흐름

### 구성

```mermaid
flowchart LR
    BU["bringup.sh"] --> L["ros2 launch<br/>open_manipulator_x"]
    BU --> CAM["usb_cam · C270<br/>/camera1/image_raw"]
    BU --> DB["dashboard.py<br/>127.0.0.1:8765 + 토큰"]
    L <--> HW["OpenManipulator-X<br/>/dev/ttyACM0"]
    DB <-- "웹소켓 /ws: 관절·영상·명령" --> BR["브라우저 앱 창"]
    DB <-- "웹소켓 /term: bash" --> BR
    CAM --> DB
    CAM --> HF["hand_follow.py<br/>카메라가 팔 끝"]
    RS["RealSense 컬러 영상"] --> HT["hand_teleop.py<br/>카메라 고정"]
    HF -- "/camera1/image_hand" --> DB
    HF & HT -- "/arm_controller/joint_trajectory" --> L
    HF & HT & DB & DN -- "그리퍼 액션" --> L
    DB & GH["go_home.py"] & DN["dance.py"] -- "follow_joint_trajectory 액션" --> L
    L -- "/joint_states" --> DB & HF & HT
```

### bringup 켜기 → 끄기

```mermaid
flowchart TD
    A(["./bringup.sh"]) --> B{"dialout 그룹 적용됨?"}
    B -- 아니요 --> B2["sg dialout 으로 다시 실행"] --> C
    B -- 예 --> C["env.sh: Jazzy, FastDDS, LOCALHOST<br/>PID 파일 기록"]
    C --> D["launch 시작<br/>별도 세션이라 Ctrl+C가 바로 가지 않음"]
    D --> E{"OMX_CAM=0?"}
    E -- 아니요 --> E2["usb_cam 실행<br/>못 찾으면 건너뜀"]
    E -- 예 --> F
    E2 --> F{"OMX_DASH=0?"}
    F -- 아니요 --> F2["dashboard.py 실행<br/>토큰 URL로 Chrome 앱 창 열기"]
    F -- 예 --> G
    F2 --> G[["launch 끝날 때까지 대기"]]
    G -- "Ctrl+C · stop.sh · 터미널 닫힘" --> H["대시보드 제어 잠금<br/>go_home.py로 홈 자세 이동"]
    H -- "Ctrl+C 한 번 더" --> I["홈 이동 중단"]
    H --> J["홈 이동 결과 기록<br/>launch에 Ctrl+C 전달"]
    I --> J
    J --> K["카메라·대시보드 종료<br/>3초 뒤 남은 프로세스 강제 종료"]
    K --> Z(["끝 · stop.sh는 결과에 따라<br/>전원 꺼도 됨 / 경고 알림"])
```

### 손 따라가기 한 프레임 처리 (hand_follow)

```mermaid
flowchart TD
    A["카메라 프레임"] --> B["MediaPipe 손 인식"]
    B --> C{"손이 보임?"}
    C -- 아니요 --> C2(["팔·그리퍼 그대로 멈춤"])
    C -- 예 --> D{"제스처<br/>연속 프레임으로 확정"}
    D -- "검지만 폄 · 10프레임" --> E["브링업 자세로 이동<br/>도착 후 검지 풀 때까지 대기"]
    D -- "중지·약지 접음 · 4프레임" --> F["HOLD: 그 자리 정지"]
    D -- 그 외 --> G["손 위치·크기 필터<br/>One Euro"]
    G --> H["joint1 좌우, joint4 상하<br/>비례제어"]
    G --> I["손 크기로 앞뒤 거리<br/>joint2·3 역기구학"]
    H & I --> J["관절 안전 범위·최소 높이·속도 제한"]
    J --> K["목표가 바뀌었을 때만<br/>joint_trajectory 전송"]
    D -- "주먹 · 4프레임" --> L["그리퍼 닫기"]
    D -- "손 폄 · 4프레임" --> M["그리퍼 열기"]
    K & E & F & L & M --> N["뼈대 그린 영상<br/>/camera1/image_hand"]
```

hand_teleop도 제스처 처리는 같고, 손의 **화면 위치를 팔 자세에 바로 대응**시키는 점만 다릅니다(가운데 = `teleop_pose.json`, 좌우 → joint1, 위아래 → 끝점 높이).

## 실행하는 법

이 저장소를 `~/mr_crab_ws`로 받았다고 가정합니다(`git clone https://github.com/yoonheon051/mr_crab.git ~/mr_crab_ws`).

1. 로봇 전원을 켜고 USB로 연결해 `/dev/ttyACM0`가 보이는지 확인합니다.
   ```bash
   ls /dev/ttyACM0
   ```
2. bringup을 실행합니다. 이 터미널은 계속 열어 둡니다.
   ```bash
   cd ~/mr_crab_ws
   ./bringup.sh
   ```
   웹캠(C270) 노드(usb_cam)도 같이 뜨고 영상이 `/camera1/image_raw` 토픽으로 나가며, bringup을 종료하면 함께 종료됩니다. 화면으로 보려면 `ros2 run rqt_image_view rqt_image_view`(설치 필요) 또는 RViz를 씁니다. 끄려면 `OMX_CAM=0 ./bringup.sh`, 다른 카메라는 `OMX_CAM=/dev/videoN ./bringup.sh`로 실행합니다.
   bringup이 웹 대시보드도 띄워 브라우저 창(Chrome 앱 창)이 자동으로 열립니다. 위쪽에 관절 각도(°/rad, 조작 가능)와 카메라 영상, 아래쪽에 `~/mr_crab_ws`에서 시작하는 터미널이 있고, 터미널에서는 `ros2` 명령이 바로 됩니다. 창을 닫았다면 bringup 터미널에 찍힌 `[bringup] 대시보드:` URL을 다시 열면 됩니다(토큰이 포함된 URL이며 bringup을 다시 켜면 바뀝니다). 서버는 `127.0.0.1`에만 열리고, 토큰과 Origin이 맞지 않으면 터미널 접속을 거부합니다. 끄려면 `OMX_DASH=0 ./bringup.sh`, 포트는 `OMX_DASH_PORT`(기본 8765)로 바꿉니다. 로그는 `/tmp/mr_crab_dashboard.log`입니다. 화면은 인터넷에서 xterm.js(jsdelivr CDN)를 불러오므로 오프라인이면 터미널이 표시되지 않습니다.
   **대시보드에서 관절 조작**: 기본은 잠겨 있고 "제어 활성화"를 체크하면 슬라이더(또는 숫자 입력 후 Enter)로 각도를 바꿀 수 있습니다. 파란 선은 실제 위치, 주황 손잡이는 목표이며 손을 떼면 명령이 나갑니다. 관절은 [관절 안전 범위](#관절-안전-범위)로 제한되고 속도는 최대 0.6 rad/s(최소 1초)입니다. "홈 자세"는 `home.json`으로(이 버튼만 안전 범위 제한을 건너뜁니다), "정지"는 제어가 꺼져 있어도 현재 위치에서 멈춥니다. bringup 종료 중 홈 이동 동안에는 제어가 잠깁니다. 테이블·물체와의 충돌은 막아 주지 않으니 팔 주변을 비우고 사용하세요.
   포트가 다르면 `OMX_PORT=/dev/ttyACM1 ./bringup.sh` 처럼 지정합니다.
   `dialout` 그룹이 셸에 적용되지 않았으면 스크립트가 알아서 `sg`로 감싸 실행합니다.
3. 다른 터미널에서 동작을 실행합니다.
   ```bash
   cd ~/mr_crab_ws
   source env.sh
   python3 go_home.py   # 홈 자세로 이동 (C++ 판: ros2 run mr_crab_control go_home home.json)
   python3 dance.py     # 춤 (약 22초, 끝나면 홈으로 복귀. C++ 판: ros2 run mr_crab_control dance home.json)
   ```

### 로봇 없이 시뮬레이션으로 실행하기

로봇이 없으면 2단계의 `./bringup.sh` 대신 `./sim.sh`를 실행합니다. ROBOTIS launch의 가짜 하드웨어(`use_mock_hardware:=true`, ros2_control mock)로 뜨고 RViz 창이 열립니다. 컨트롤러·토픽·액션 이름이 실물과 같아서 3단계의 명령과 대시보드, `music_dance`, `hand_teleop`을 그대로 쓸 수 있습니다. 직렬 포트를 쓰지 않으므로 `dialout` 그룹도 필요 없습니다.

```bash
./sim.sh                        # 가짜 하드웨어 + RViz + 대시보드
OMX_RVIZ=0 ./sim.sh             # RViz 없이 (대시보드로만 보기)
OMX_CAM=/dev/video0 ./sim.sh    # 웹캠도 (hand_teleop 을 노트북 웹캠으로 시험)
```

- 켜지면 실물처럼 bringup 자세(`ready.json`)로 가고, Ctrl+C나 `./stop.sh`로 끄면 홈 자세로 간 뒤 종료합니다(종료 경로도 시험할 수 있음).
- **물리가 없습니다.** 보낸 명령이 그대로 현재 위치가 되므로 궤적 모양·타이밍·관절 범위·그리퍼 일정은 확인할 수 있지만, 모터 토크·관성·충돌·물체 잡기는 확인할 수 없습니다. 실물로 옮길 때는 속도·진폭을 낮춰 시작하세요.
- 웹캠은 `OMX_CAM`을 줄 때만 켭니다. `hand_follow`는 카메라가 팔에 달려 함께 움직이는 구조라 시뮬레이션에서는 맞지 않고, 카메라가 고정인 `hand_teleop`은 그대로 됩니다.

## 끄는 법

- **bringup 터미널에서 `Ctrl+C`**: 홈 자세로 천천히 이동한 뒤 종료합니다.
- **다른 터미널에서**:
  ```bash
  ~/mr_crab_ws/stop.sh
  ```
  똑같이 홈 이동 후 종료하고, 끝나면 터미널 벨과 데스크톱 알림으로 "이제 전원을 꺼도 됩니다"라고 알려 줍니다. 홈 이동이 실패했거나 60초 안에 끝나지 않으면 경고를 띄웁니다.
- **홈 이동 중에 `Ctrl+C`를 한 번 더**: 이동을 중단하고 즉시 종료합니다.
- `kill -9`이나 전원 차단은 홈 이동을 처리할 수 없습니다.

## 주의

- 동작을 실행하기 전에 팔 주변을 비우세요. 홈 자세는 접힌 자세이고, 동작 중에는 팔이 크게 회전합니다.
- `dance.py`의 속도는 `MAX_SPEED`(기본 1.2 rad/s)로, 동작은 `STEPS`로 바꿀 수 있습니다. 새 동작은 아래 관절 안전 범위 안에서 만드세요.
- `stop.sh`는 `bringup.sh`가 켜질 때 남긴 PID 파일(`/tmp/mr_crab_bringup.pid`)로 프로세스를 찾습니다. `bringup.sh`를 거치지 않고 직접 띄운 launch는 `pkill -INT -f "ros2 launch open_manipulator_bringup"`으로 종료하세요(이때는 홈 이동을 하지 않습니다).

### 관절 안전 범위

관절 목표를 자를 때 쓰는 범위입니다(rad, 그리퍼는 m). 대시보드 슬라이더는 전부, hand_follow / hand_teleop(Python·C++ 모두)과 rc100_teleop은 joint2~4를 씁니다(joint1은 각자의 `--pan-range`·`pan_min/pan_max`로 제한).

| 관절 | 범위 |
|---|---|
| joint1 | -3.14 ~ 3.14 |
| joint2 | -1.5 ~ 1.5 |
| joint3 | -1.5 ~ 1.4 |
| joint4 | -1.7 ~ 1.97 |
| 그리퍼 | -0.011 ~ 0.02 |

이 값은 로봇이 실제로 움직일 수 있는 범위(하드웨어·URDF 한계)가 아니라, 그보다 좁게 잡은 **소프트웨어 안전 범위**입니다. 그래서 접힌 홈 자세(`home.json`, joint2 -2.06)는 이 범위 밖이고, 홈 자세로 가는 동작(go_home, dance 마지막 복귀, 대시보드 "홈 자세")만 이 제한을 거치지 않습니다.

## 카메라 영상이 끊길 때

- 증상: `/camera1/image_raw`가 1~10fps로 들쭉날쭉하고 수 초씩 멈춤. 장치를 직접 읽으면(`v4l2-ctl --stream-mmap`) 30fps인데 ROS 토픽만 끊기면 이 문제입니다.
- 원인: 프레임(640x480 RGB ≈ 0.9MB)이 FastDDS 기본 공유메모리 세그먼트(≈0.5MB)보다 커서 UDP 조각 전송으로 밀려 유실됨. `env.sh`가 `fastdds_shm.xml`(세그먼트 128MB)을 적용해 해결합니다.
- 반드시 `env.sh`를 source한 셸에서 실행해야 적용됩니다(`bringup.sh`/`stop.sh`/대시보드 터미널은 자동). 해상도를 크게 올리면 세그먼트(`segment_size`)도 함께 키우세요.
- 확인: `source env.sh; ros2 topic hz /camera1/image_raw` (30fps 근처여야 정상). USB 허브 뒤에 꽂으면 카메라가 리셋되기도 하니 본체 포트에 직접 연결하세요.

## 손 따라가기 (hand_follow)

bringup이 켜진 상태에서 대시보드 터미널(또는 다른 터미널)에서 실행합니다.
```bash
cd ~/mr_crab_ws
./hand_follow.sh --dry-run     # 1) 로봇은 안 움직이고 인식만 확인 (대시보드에 손 뼈대와 중앙 십자가 표시됨)
./hand_follow.sh               # 2) 실제로 팔 제어. 종료는 Ctrl+C (팔은 그 자세 그대로, 홈으로 가지 않음)
```
- 손바닥(손목+손가락 뿌리 5점의 평균)이 화면 중앙에 오도록 **joint1(좌우)**, **joint4(상하 기울기)**를 비례제어합니다. 카메라가 팔 끝에 달려 있다고 가정합니다.
- **제스처**(손가락 접힘 기준, 서로 겹치지 않음. 터미널에 `[hand] …`로 알려 주고 화면에 상태가 표시됨)
  - **주먹**(네 손가락 모두 접힘) → 그리퍼 닫기 / **손 펴기**(접힌 손가락 1개 이하) → 그리퍼 열기. 4프레임 연속일 때만 바뀝니다(`--confirm`).
  - **정지**: 중지·약지를 접고 새끼는 펴면(검지는 상관없음) 팔이 그 자리에서 멈추고(`HOLD`), 풀면 다시 따라갑니다. 그리퍼는 그대로입니다.
  - **검지(브링업 자세)**: 검지만 펴고 나머지 셋을 접으면 **브링업 자세**(`ready.json` = bringup이 켜질 때 팔이 가는 자세 `[0, -1.0, 1.0, 0]`, 팔이 펴져 있어 추적을 이어가기 좋음)로 0.35 rad/s로 천천히 이동합니다(`--home-speed`). 접힌 홈 자세로 보내려면 `--pose-file home.json`, 다른 자세는 JSON 파일을 만들어 지정합니다. 큰 동작이라 10프레임 연속일 때만 발동하고(`--home-confirm`), 이동 중에는 추적을 멈추며, 중지·약지를 접으면(정지 제스처) 중단합니다. 도착하면 `자세 도착`이 찍히고, 검지를 풀 때까지 대기하다가 풀면 그 자세에서 다시 추적합니다. 계속 검지를 들고 있어도 다시 출발하지 않습니다. **Ctrl+C로 종료해도 이미 시작된 이동은 계속됩니다.** 충돌 감지는 없으니 팔이 움직이는 경로를 비워 두세요.
- 손이 안 보이면 그리퍼와 팔 모두 그 상태로 멈춥니다.
- **처음에는 반드시 팔 주변을 비우고 `--dry-run` 후, 손을 천천히 움직여 방향을 확인하세요.** 손을 화면 오른쪽/아래로 옮겼을 때 팔이 반대로 돌면 `--pan-sign 1`(기본 -1), `--tilt-sign -1`(기본 1)로 뒤집습니다.
- 주요 옵션: `--gain`(기본 0.8, 클수록 빠름/흔들림), `--max-rate`(0.4 rad/s), `--deadband`(0.06), `--pan-range`(±1.5 rad), `--tilt-min/--tilt-max`(-1.0~1.5), `--no-gripper`, `--confirm`(4). 전체는 `./hand_follow.sh --help`.
- **앞뒤 이동**: 손이 화면에서 차지하는 크기(손바닥 대각선/화면 높이)를 거리 대용으로 씁니다. 시작할 때 손 크기(15프레임 평균)를 기준으로 삼고, 손이 작아지면(멀어지면) 다가가고 커지면(가까워지면) 물러납니다. joint2·3을 평면 역기구학으로 풀어 카메라가 시선 방향으로 평행 이동하고 joint4가 기울기를 보상합니다. 시작하면 먼저 손을 원하는 거리에 두세요(기준이 정해지면 `[hand] 기준 손 크기 …` 출력). 반대로 움직이면 `--depth-sign -1`, 끄려면 `--no-depth`, 기준값을 직접 주려면 `--ref-size`. 안전장치: 허용 오차 18%, 최대 0.06m/s, 한 번의 추적에서 최대 ±0.12m, 끝점·joint4 최소 높이 0.05m, [관절 안전 범위](#관절-안전-범위) 도달 시 그 방향 이동 중단(화면에 `limit: …` 표시). 손을 돌리거나 기울이면 크기가 변해 팔이 조금 움직일 수 있습니다.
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

**무엇을 하나** (특이점 계산은 [singularity_analysis](https://github.com/yoonheon051/singularity_analysis)에서 가져와 OMX에 맞춤. 자세한 출처는 [아래](#특이점-계산의-출처))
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
# RealSense 컬러 영상 켜기 (깊이는 아직 쓰지 않으므로 끔). 토픽 이름은 ros2 topic list로 확인
ros2 launch realsense2_camera rs_launch.py enable_depth:=false rgb_camera.color_profile:=640x480x30
./hand_teleop.sh --dry-run                       # 1) 인식만 확인 (기본 토픽 /camera/camera/color/image_raw)
./hand_teleop.sh                                 # 2) 실제 제어. C270으로 시험하려면 --topic /camera1/image_raw
```
- 손이 화면 **가운데**면 팔은 기준 자세(`teleop_pose.json`), 손이 **좌우**로 가면 joint1이 회전(화면 끝에서 ±0.8rad, `--yaw-range`. 기준 자세에서 최대 ±1.2rad, `--pan-range`), **위아래**로 가면 끝점 높이가 변합니다(화면 끝에서 ±8cm, `--z-range`). 높이는 평면 역기구학으로 joint2·3을 풀고 joint4가 그리퍼 피치를 그대로 유지합니다. 모든 관절이 같은 비율로 동시에 움직이고(속도 `--max-speed` 0.5rad/s), [관절 안전 범위](#관절-안전-범위)·최소 높이(`--min-height`)를 넘으면 그 범위 안에서 멈춥니다.
- **방향이 반대면**: 손을 오른쪽으로 옮겼을 때 팔이 반대로 가면 `--pan-sign 1`(기본 -1, 카메라가 로봇과 같은 방향을 볼 때), 손을 올렸는데 팔이 내려가면 `--z-sign -1`. 카메라가 로봇을 마주 보는 거울 배치면 `--pan-sign 1`일 가능성이 큽니다.
- 가운데 위치는 `--neutral-x/--neutral-y`, 가운데 허용 범위는 `--deadzone`, 반응성은 `--smooth`(클수록 빠름)로 조절합니다.
- 제스처는 hand_follow와 같습니다: 주먹=그리퍼 닫기, 폄=열기, 중지·약지 접고 새끼 폄=그 자리 정지(풀면 부드럽게 다시 따라감), 검지만 폄=기준 자세로 이동.
- 처음 손을 보면 팔은 현재 자세에서 매핑된 자세로 부드럽게 이동합니다. 손을 가운데 두고 시작하면 움직임이 가장 작습니다. 팔이 움직이는 범위를 비우고, 처음에는 `--dry-run`으로 확인하세요.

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
- 기본 범위(`z_range` 0.08)에서는 팔꿈치 지표가 0.65 아래로 내려가지 않아(13 cm에서도 0.31) **원본과 동작이 같습니다**. 범위를 크게 하면 원본도 팔이 완전히 펴집니다. 비교 스크립트의 `z_range 0.25`에서 원본은 지표 0.0000까지, C++은 0.1002에서 멈췄습니다.
- 특이점 한계를 끄면 원본 `control()`과 매 프레임 같은 명령을 냅니다(`z_range` 0.08, 0.13, 0.25 모두 차이 0, `compare_with_python.py`).
- **아직 실제 로봇으로는 확인하지 않았습니다.** 처음에는 `--dry-run`으로 화면의 `[C++] yaw … z …`를 보고, 팔 주변을 비운 뒤 손을 천천히 움직이세요.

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
- **속도**: 각 층의 진폭을 템포에 맞춰 줄이고, 점마다 관절 변화량도 한 번 더 잘라 모든 관절이 `max_speed`(1.5 rad/s) 이하로 움직입니다. 모든 자세가 [관절 안전 범위](#관절-안전-범위) 안이고 팔꿈치 특이점에서 멉니다(joint3 > 0).
- 매개변수: `amp`(0.6, 동작 크기 0~1), `max_speed`(1.5), `latency`(0.1초, 음악을 튼 뒤 소리가 나기까지. 소리가 늦게 들리면 키움), `mute`(false), `gripper`(true).
- 곡이 길어서 dance와 달리 **Ctrl+C를 누르면 궤적을 취소해 그 자리에서 멈추고** 음악도 끕니다(130으로 종료). 끝나면 기준 자세에서 멈추고, 홈으로 가려면 `go_home`을 이어서 실행하세요. 종료 코드는 dance와 같습니다.
- 확인: `music_beats.py`의 분석 시험(cheolpuduck 시험을 옮김, numpy가 있으면 numpy 구현과 값 비교), C++ 단위 시험(박자 파일, 층, 70~140 BPM·비트 흔들림에서 속도·범위·그리퍼), `compare_with_python.py`(Python이 쓴 박자 파일 → C++ 궤적, 96/128/170 BPM). **실제 로봇·시뮬레이션에서는 아직 돌려 보지 않았습니다.** [`./sim.sh`](#로봇-없이-시뮬레이션으로-실행하기)로 RViz에서 먼저 보는 것을 권합니다.

## RC-100 조종기로 움직이기 (rc100_teleop)

TurtleBot3 에 들어 있는 **RC-100 조종기**로 팔을 움직입니다. 조종기는 BT-410 블루투스로 버튼 상태를 보내고, 받는 쪽 BT-410 을 USB-시리얼 어댑터에 꽂으면 PC 에서 시리얼 포트(`/dev/ttyUSB*`, 57600 bps)로 보입니다.

```mermaid
flowchart LR
    RC["RC-100<br/>+ BT-410"] -- 블루투스 --> RX["BT-410<br/>+ USB 어댑터<br/>/dev/ttyUSB0"]
    RX --> N["rc100_teleop<br/>(C++)"]
    N -- "/arm_controller/joint_trajectory" --> L["open_manipulator_x"]
    N -- "그리퍼 액션" --> L
    L -- "/joint_states" --> N
```

**준비**
1. 받는 쪽 BT-410 을 USB-시리얼 어댑터에 꽂습니다. U2D2 를 쓰면 UART(4핀) 포트에 꽂습니다. 일반 USB-TTL 어댑터는 3.3/5V·GND·TX·RX 를 BT-410 핀 배치에 맞춰 연결합니다.
2. 조종기 쪽 BT-410 과 짝을 짓습니다 (BT-410 설명서의 페어링 방법을 따릅니다).
3. 어댑터 포트를 확인합니다: `ls /dev/ttyUSB*`. 로봇팔은 `/dev/ttyACM0` 이니 헷갈리지 않게 합니다.

**실행** (bringup 이 켜진 상태에서)
```bash
./build_cpp.sh                       # 처음 한 번
./rc100_teleop.sh --dry-run          # 먼저: 팔은 안 움직이고 버튼만 확인 ("버튼: U+1" 처럼 찍힘)
./rc100_teleop.sh                    # 실제로 움직이기 (포트가 다르면 RC100_PORT=/dev/ttyUSB1)
```

| 버튼 | 동작 |
|---|---|
| ← / → | joint1 좌우 회전 (0.5 rad/s) |
| ↑ / ↓ | 그리퍼 끝을 위 / 아래로 (4 cm/s) |
| 1 / 3 | 앞 / 뒤로 (4 cm/s) |
| 2 | 정지 (지금 자세에 멈춤, 누르고 있는 동안 조그 안 함) |
| 4 | 시작 자세(`ready.json`)로 이동. 이동 중에는 2 번(정지)만 받음 |
| 5 / 6 | 그리퍼 열기 / 닫기 |

- 위아래·앞뒤는 그리퍼 각도(피치)를 그대로 둔 채 joint2·3 을 평면 역기구학으로 움직입니다 (`teleop_core` 의 `solve_ik`).
- 버튼을 누르고 있는 동안만 움직이고, 패킷이 0.3 초 동안 안 오면(신호 끊김·전원 꺼짐) 손을 뗀 것으로 보고 멈춥니다. 목표가 실제 팔보다 0.15 rad 넘게 앞서면 더 밀지 않습니다.
- 안전: [관절 안전 범위](#관절-안전-범위), 최소 높이 5 cm, 팔꿈치 특이점 지표 0.10 아래로 더 들어가지 않음(팔이 다 펴지기 전에 멈춤). 접힌 홈 자세(`home.json`)는 안전 범위 밖이라 거기서는 위아래·앞뒤가 막힙니다. 이때는 4 번으로 시작 자세에 먼저 갑니다.
- 매개변수: `OMX_CTRL_ARGS="-p yaw_speed:=0.3 -p lin_speed:=0.02" ./rc100_teleop.sh`. ← 를 눌렀을 때 반대로 돌면 `-p pan_sign:=-1.0`.
- 토픽: `/rc100/buttons`(UInt16, 눌린 버튼 비트), `/rc100/state`(String, 목표 자세·한계 안내).
- 패킷 해석과 조그 계산은 ROS 와 무관한 `src/rc100_core.cpp` 이고, 패킷 깨짐·한계·특이점·신호 끊김·정지 동작을 `test/test_rc100_core.cpp` 가 확인합니다. **아직 실제 조종기와 로봇으로는 확인하지 않았습니다.** 1·3 번 버튼 위치가 손에 안 맞으면 알려 주세요(버튼 배치는 코드 한 곳에서 바꿀 수 있습니다).

## 특이점 계산의 출처

팔꿈치 특이점 관련 계산은 [yoonheon051/singularity_analysis](https://github.com/yoonheon051/singularity_analysis)에서 가져왔습니다. 원래는 6축 M0609용 ros2_control 컨트롤러(`singularity_avoidance_controller`)라 그대로 쓸 수 없어서, 식만 4축 OMX 평면 팔에 맞게 옮겼습니다.

| 가져온 것 | singularity_analysis | mr_crab |
|---|---|---|
| 팔꿈치 특이점 지표 (위치 Jacobian 두 열 사이 각의 sin) | elbow 지표 | `cpp/mr_crab_control/include/mr_crab_control/omx_planar.hpp` `elbow_index()` |
| 경계값 0.10 (sin 5.7°) | `ELBOW_LIMIT` | `elbow_stop` 매개변수 |
| 속도 감쇠(velocity damper) 하한 b(s), 영향 구간·이득·탈출 이득 | `damper_bound` | `follow_core.cpp` `damper_bound()`, hand_follow 앞뒤 이동 |

손목·어깨 특이점은 평면 4축 팔에는 해당하지 않아 가져오지 않았습니다. hand_teleop은 감속 대신 같은 지표와 경계값으로 역기구학 해를 거릅니다. 지표가 원래 정의와 같은지는 `test_follow_core`가 Jacobian 열로 직접 계산해 확인합니다.
