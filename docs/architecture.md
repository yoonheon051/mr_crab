# 파일과 동작 흐름

[README](../README.md)

## 파일

| 파일 | 설명 |
|---|---|
| `fastdds_shm.xml` | FastDDS 공유메모리 세그먼트를 키운 설정 (env.sh가 적용). 카메라 영상 프레임 유실 방지 |
| `env.sh` | ROS 2 환경 설정 (Jazzy, FastDDS, 로컬호스트 디스커버리, 포트 `/dev/ttyACM0`). `.bashrc`는 건드리지 않음 |
| `bringup.sh` | 하드웨어 bringup. 종료 시 홈 자세로 이동한 뒤 종료 |
| `sim.sh` | 로봇 없이 시뮬레이션 bringup (가짜 하드웨어 + RViz + 대시보드). [로봇 없이 시뮬레이션으로 실행하기](running.md#로봇-없이-시뮬레이션으로-실행하기) |
| `dashboard.py` / `dashboard.html` / `dashboard_rc.sh` | 웹 대시보드(관절 각도 + 카메라 영상 + 터미널). bringup이 자동으로 띄움 |
| `hand_follow.sh` / `hand_follow.py` | 손 따라가기: 손바닥이 카메라 중앙에 오도록 관절을 움직이고, 주먹이면 그리퍼를 닫음 |
| `hand_follow_cpp.sh` / `cpp/mr_crab_control/` | 손 따라가기의 제어 부분을 C++ 노드(`hand_follow_controller`)로 돌림. 팔꿈치 특이점 앞에서 앞뒤 이동을 멈춤. [손 따라가기: C++ 제어 + 팔꿈치 특이점 감속](hand-control.md#손-따라가기-c-제어--팔꿈치-특이점-감속) 참고 |
| `build_cpp.sh` | C++ 패키지 빌드 (`--test`면 시험까지). `env.sh`가 빌드 결과(`install/`)를 자동으로 source |
| `hand_teleop.sh` / `hand_teleop.py` | 손 따라 움직이기(참참참): **고정된 카메라**로 손의 좌우/상하 위치를 보고 로봇팔이 같이 좌우/상하로 움직임. `--depth`면 RealSense로 잰 거리로 앞뒤도 |
| `hand_depth.py` | 깊이 영상에서 손까지의 거리를 잼 (`hand_teleop --depth`). [앞뒤로도 움직이기](hand-control.md#앞뒤로도-움직이기---depth-realsense) 참고 |
| `hand_teleop_cpp.sh` | 손 따라 움직이기의 제어 부분을 C++ 노드(`hand_teleop_controller`)로 돌림. 팔꿈치 특이점 앞의 높이까지만 씀. [손 따라 움직이기: C++ 제어](hand-control.md#손-따라-움직이기-c-제어) 참고 |
| `teleop_pose.json` | 텔레오퍼레이션 기준 자세(손이 화면 가운데일 때). 위아래 ±13cm 범위가 대칭이 되도록 고른 자세 |
| `rc100_teleop.sh` / `cpp/mr_crab_control/src/rc100_teleop.cpp` | **RC-100 조종기**로 팔 움직이기 (BT-410 + USB-시리얼 어댑터). [RC-100 조종기로 움직이기 (rc100_teleop)](rc100.md#rc-100-조종기로-움직이기-rc100_teleop) 참고 |
| `stop.sh` | 다른 터미널에서 bringup을 안전하게 종료 |
| `go_home.py` | 팔 4축을 `home.json` 자세로 이동 (그리퍼는 그대로). C++ 판은 `go_home`([홈 이동: C++ go_home](motions.md#홈-이동-c-go_home)) |
| `home.json` | 홈 자세 (joint1~4, rad) |
| `ready.json` | 브링업 자세 (bringup이 켜질 때 팔이 가는 자세). 손 따라가기의 검지 제스처 목표 |
| `dance.py` | 춤 동작 실행 후 홈 자세로 복귀. C++ 판은 `dance`([댄스: C++ dance](motions.md#댄스-c-dance)) |
| `music_beats.py` / `music_dance` | 음악 박자·세기에 맞춰 춤추기. 곡 분석은 Python(librosa), 안무·실행은 C++. [음악에 맞춰 춤추기 (music_dance)](motions.md#음악에-맞춰-춤추기-music_dance) |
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
    RS["RealSense 컬러·깊이"] --> HT["hand_teleop.py<br/>카메라 고정"]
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

hand_teleop도 제스처 처리는 같고, 손의 **화면 위치를 팔 자세에 바로 대응**시키는 점만 다릅니다(가운데 = `teleop_pose.json`, 좌우 → joint1, 위아래 → 끝점 높이, `--depth`면 손까지의 거리 → 끝점 앞뒤).

## 특이점 계산의 출처

팔꿈치 특이점 관련 계산은 [yoonheon051/singularity_analysis](https://github.com/yoonheon051/singularity_analysis)에서 가져왔습니다. 원래는 6축 M0609용 ros2_control 컨트롤러(`singularity_avoidance_controller`)라 그대로 쓸 수 없어서, 식만 4축 OMX 평면 팔에 맞게 옮겼습니다.

| 가져온 것 | singularity_analysis | mr_crab |
|---|---|---|
| 팔꿈치 특이점 지표 (위치 Jacobian 두 열 사이 각의 sin) | elbow 지표 | `cpp/mr_crab_control/include/mr_crab_control/omx_planar.hpp` `elbow_index()` |
| 경계값 0.10 (sin 5.7°) | `ELBOW_LIMIT` | `elbow_stop` 매개변수 |
| 속도 감쇠(velocity damper) 하한 b(s), 영향 구간·이득·탈출 이득 | `damper_bound` | `follow_core.cpp` `damper_bound()`, hand_follow 앞뒤 이동 |

손목·어깨 특이점은 평면 4축 팔에는 해당하지 않아 가져오지 않았습니다. hand_teleop은 감속 대신 같은 지표와 경계값으로 역기구학 해를 거릅니다. 지표가 원래 정의와 같은지는 `test_follow_core`가 Jacobian 열로 직접 계산해 확인합니다.
