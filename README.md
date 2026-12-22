# mr_crab

**OpenManipulator-X** 로봇팔을 손동작, 음악, 조종기로 움직이는 ROS 2 Jazzy 프로젝트입니다.
켜고 끄는 스크립트와 웹 대시보드까지 들어 있고, 로봇이 없어도 시뮬레이션으로 실행할 수 있습니다.

## 할 수 있는 것

| 기능 | 실행 | 설명 |
|---|---|---|
| 손 따라가기 | `./hand_follow.sh` | 팔 끝 카메라로 손바닥을 따라가고, 주먹을 쥐면 그리퍼를 닫음 |
| 손 따라 움직이기 | `./hand_teleop.sh` | 고정 카메라로 본 손의 좌우·상하 위치를 팔이 그대로 따라 함. RealSense가 있으면 `--depth`로 앞뒤까지 |
| 음악에 맞춰 춤추기 | `music_dance` | 곡의 박자와 세기를 분석해 안무와 그리퍼 동작을 만듦 |
| 조종기로 움직이기 | `./rc100_teleop.sh` | RC-100 버튼으로 팔 끝과 그리퍼를 조작 |
| 웹 대시보드 | 자동으로 켜짐 | 관절 각도 조작, 카메라 영상, 터미널 |

- **안전하게 끄기:** 종료하면 홈 자세로 돌아간 뒤 꺼지고, 전원을 꺼도 되는지 알려 줍니다.
- **팔꿈치 특이점 회피:** C++ 제어는 팔이 완전히 펴지기 전에 멈춥니다. 계산은 [singularity_analysis](https://github.com/yoonheon051/singularity_analysis)에서 가져와 4축 팔에 맞췄습니다([출처](docs/architecture.md#특이점-계산의-출처)).
- **Python과 C++ 비교:** 특이점 회피를 끄면 C++ 제어가 원본 Python과 같은 명령을 내는지 CI에서 확인합니다.

> **확인 상태:** C++ 판(`hand_follow_cpp`, `hand_teleop_cpp`, `go_home`, `dance`)과 `music_dance`, `rc100_teleop`, `hand_teleop --depth`는 시험만 통과했고, **아직 실제 로봇에서는 확인하지 않았습니다.**

## 구조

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

## 빠른 시작

Ubuntu 24.04, ROS 2 Jazzy와 ROBOTIS의 `open_manipulator_bringup` 패키지가 필요합니다. C++ 기능은 `./build_cpp.sh`로 한 번 빌드합니다.

```bash
git clone https://github.com/yoonheon051/mr_crab.git ~/mr_crab_ws
cd ~/mr_crab_ws
```

**로봇 없이** (가짜 하드웨어 + RViz + 대시보드)
```bash
./sim.sh
```

**실제 로봇** (USB로 연결하면 `/dev/ttyACM0`)
```bash
./bringup.sh
```

켜 둔 채로 **다른 터미널**에서 움직입니다.
```bash
cd ~/mr_crab_ws
source env.sh
python3 dance.py     # 춤 (약 22초, 끝나면 홈으로 복귀)
python3 go_home.py   # 홈 자세로 이동
```

끌 때는 bringup 터미널에서 `Ctrl+C`를 누르거나 `./stop.sh`를 실행합니다. 두 방법 모두 홈 자세로 이동한 뒤 종료합니다.

> ⚠️ 충돌 감지가 없습니다. 움직이기 전에 팔 주변을 비우고, 손으로 움직이는 기능은 `--dry-run`으로 먼저 확인하세요. 자세한 내용은 [주의](docs/running.md#주의)와 [관절 안전 범위](docs/running.md#관절-안전-범위)에 있습니다.

## 문서

| 문서 | 내용 |
|---|---|
| [켜고 끄기 · 안전 · 카메라](docs/running.md) | bringup, 시뮬레이션, 대시보드 조작, 종료, 관절 안전 범위, 영상 끊김 |
| [손으로 움직이기](docs/hand-control.md) | hand_follow, hand_teleop, 제스처, 떨림 줄이기, C++ 제어 |
| [홈 이동과 춤](docs/motions.md) | go_home, dance, music_dance |
| [RC-100 조종기](docs/rc100.md) | 준비, 버튼 배치, 안전 |
| [파일과 동작 흐름](docs/architecture.md) | 파일 목록, 흐름도, 특이점 계산의 출처 |
