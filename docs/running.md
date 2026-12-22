# 켜고 끄기 · 안전 · 카메라

[README](../README.md)

실제 로봇과 시뮬레이션을 켜고 끄는 법, 관절 안전 범위, 카메라 영상 문제를 정리한 문서입니다.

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
