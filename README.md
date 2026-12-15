# 2026 로보틱스와 인공지능 기말 프로젝트 — Team G6

Isaac Sim의 Duckiebot이 카메라 영상처리로 검은 라인을 따라가 빨간 정지선에 멈추면 SO-101이 큐브를 싣는 통합 미션과, 실물 SO-101의 ACT 모방학습을 구현하는 저장소입니다.

- 시연 영상: [`media/G6_demo.mp4`](media/G6_demo.mp4) (R2 → R3 → R4 → R5 → R6, 1분 17초, 구간마다 배속·생략 구간을 화면에 표시)
- R2 원본 속도 영상: [`media/R2_A01_line_follow.mp4`](media/R2_A01_line_follow.mp4) (시험 A-01, 67초, 편집·배속 없음)

### 진행 현황 (2026-12-15)

| 요구사항 | 내용 | 상태 |
|---|---|---|
| R1 | Duckiebot 모델, LED 서비스, 저수준·고수준 바퀴 제어, 카메라 토픽 | ✅ 구현·동작 확인 |
| R2 | 영상처리 라인 추종, 라인 놓침 처리, 정지선 정지 | ✅ 구현, 시험 4회 성공 ([시험 기록](docs/test_records.md)) |
| R3 | SO-101 URDF 임포트, ROS 2 관절 제어, 경로점 Pick-and-Place | ✅ 구현, 시험 3회 성공 ([시험 기록](docs/test_records.md)) |
| R4 | Leader arm 원격조작 | 🟡 녹화 재생 방식으로 구현. pan·elbow·lift·roll은 실물과 같이 움직임, wrist_flex·gripper는 거의 안 움직임 (재실험 못함) ([R4 기록](docs/r4_teleop.md)) |
| R5 | 실물 ACT 모방학습 | ✅ 데이터 25 에피소드, 학습 100,000 스텝, 실물 평가 10회 (학습 위치 3/5, 새 위치 0/5) ([평가 기록](lerobot/eval_report.md)) |
| R6 | 통합 미션 | 🟡 시험 1회(I-01): 출발 → 라인 추종 → 정지 → LED green → 경로점 실행 → LED blue까지 자동 진행, **큐브 적재는 실패** ([시험 기록](docs/test_records.md#r6-통합-미션-i-01)) |

---

## 1. 시스템 구성

| 항목 | Isaac Sim 실행 PC (실습실, 주 환경) | 예비 환경 (12-12 개발) |
|---|---|---|
| Isaac Sim | 5.1.0 (Windows, `C:\isaacsim`) | 6.2.0 (Windows 11) |
| ROS 2 | Humble — WSL2 Ubuntu 22.04에서 노드 실행, Isaac Sim은 내장 Humble 라이브러리 사용 | Jazzy — Pixi (IsaacSim-ros_workspaces `jazzy_ws`) + Zenoh |
| GPU | RTX 3060 12GB (드라이버 560.94) | RTX 5060 8GB |
| 측정 성능 | 카메라 토픽 20.4 Hz, 실시간 비율 0.40 | 카메라 토픽 약 46 Hz |

자세한 설치·실행 순서: [docs/environment_setup.md](docs/environment_setup.md)

실물 장비 (R4·R5): SO-101 leader/follower, Jetson (LeRobot 0.7.0, `lerobot-rollout`), 손목 카메라 1대 (`wrist`, 640×480, 25 fps). 학습은 Google Colab A100 (LeRobot 0.4.4).

## 2. 인터페이스 표

| 이름 | 종류 · 타입 | 발행 / 제공 | 구독 / 호출 | 단위 · 의미 |
|---|---|---|---|---|
| `/duckie/cmd_vel` | 토픽 · `geometry_msgs/msg/Twist` | `line_follower`, 사람(`ros2 topic pub`) | `duckie_drive` | `linear.x` [m/s], `angular.z` [rad/s] (+ = 반시계) |
| `/duckie/wheel_left_cmd`, `/duckie/wheel_right_cmd` | 토픽 · `std_msgs/msg/Float64` | `duckie_drive`, 사람 | `duckie_drive` | 바퀴 각속도 [rad/s] (저수준 제어) |
| `/joint_command` | 토픽 · `sensor_msgs/msg/JointState` | `duckie_drive` (20 Hz) | Isaac Sim Joint States 그래프 | `name=[wheel_joint_left, wheel_joint_right]`, `velocity` [rad/s]. 0.5 s 동안 명령이 없으면 0 |
| `/joint_states` | 토픽 · `sensor_msgs/msg/JointState` | Isaac Sim Joint States 그래프 | (확인용) | 바퀴 관절 상태 |
| `/duckie/camera/image_raw` | 토픽 · `sensor_msgs/msg/Image` | Isaac Sim Camera 그래프 | `line_follower`, `grab_frame` | 640×480, `rgb8` |
| `/camera_info` | 토픽 · `sensor_msgs/msg/CameraInfo` | Isaac Sim Camera 그래프 | — | 카메라 내부 파라미터 |
| `/duckie_led_control/{red,green,blue,off}` | 서비스 · `std_srvs/srv/Trigger` | `duckie_led` | 사람, mission manager(예정) | LED 색 바꾸기 |
| `/duckie/led_state` | 토픽 · `std_msgs/msg/String` | `duckie_led` | — | 현재 LED 색 이름 |
| `/set_prim_attribute` | 서비스 · `isaac_ros2_messages/srv/SetPrimAttribute` | Isaac Sim ROS2 Service Prim 노드 | `duckie_led` | `/World/duckiebot/body/led`의 `primvars:displayColor` 변경 |
| `/duckie/line_debug` | 토픽 · `sensor_msgs/msg/Image` | `line_follower` | `rqt_image_view` | 검출 결과 그림 (라인=하늘색, 정지선=자홍색) |
| `/mission/arrived` | 토픽 · `std_msgs/msg/Bool` | `line_follower` | mission manager(예정) | 정지선에서 멈추면 `True` 1회 |
| `/line_follower/restart` | 서비스 · `std_srvs/srv/Trigger` | `line_follower` | 사람, mission manager(예정) | FOLLOW 상태로 다시 시작, `/mission/arrived` = `False` |
| `/mission/load_start` | 토픽 · `std_msgs/msg/Bool` | `mission_manager` | `so101_pick_place` | `True` = 적재 시작 |
| `/mission/loaded` | 토픽 · `std_msgs/msg/Bool` | `so101_pick_place` | `mission_manager` | 경로점 적재 실행 끝 (`True` 1회) |
| `/mission/state` | 토픽 · `std_msgs/msg/String` | `mission_manager` | — | DRIVING / ARRIVED / LOADING / DONE / FAILED |
| `/so101/joint_states`, `/so101/joint_command` | 토픽 · `sensor_msgs/msg/JointState` | Isaac Sim / `so101_mode_mux` (mux 없이 쓸 때는 `so101_pick_place`) | `so101_pick_place`, `so101_teleop_replay` / Isaac Sim | SO-101 관절 6개 [rad] |
| `/so101/waypoint_cmd`, `/so101/teleop_cmd` | 토픽 · `sensor_msgs/msg/JointState` | `so101_pick_place` (`-p cmd_topic:=/so101/waypoint_cmd`) / `so101_teleop_replay` | `so101_mode_mux` | 모드별 관절 명령 [rad] |
| `/so101_mode/waypoint`, `/so101_mode/teleop` | 서비스 · `std_srvs/srv/Trigger` | `so101_mode_mux` | 사람 | 모드 전환 (선택된 쪽만 `/so101/joint_command`로 전달) |
| `/so101/mode` | 토픽 · `std_msgs/msg/String` | `so101_mode_mux` | — | 현재 모드 (1 Hz) |
| `/so101_teleop/start` | 서비스 · `std_srvs/srv/Trigger` | `so101_teleop_replay` | 사람 | 리더팔 녹화를 처음부터 다시 재생 |

**미션 신호 중복 수신·재실행 방지**
- 지금 구현된 부분: `line_follower`는 `ARRIVED` 상태에 들어간 **그 순간에만** `/mission/arrived=True`를 한 번 발행하고, 이후에는 `/line_follower/restart` 서비스를 받기 전까지 `ARRIVED`(정지)를 유지합니다. 같은 정지선을 계속 보고 있어도 다시 발행하지 않습니다.
- `mission_manager`: 각 신호는 그 신호를 기다리는 상태에서 처음 한 번만 처리하고(잠금으로 동시 수신도 한 번만), 다른 상태에서 오거나 두 번째로 온 신호는 로그만 남기고 무시합니다. LED blue는 LOADING 상태에서 `/mission/loaded=True`를 받은 뒤에만 켭니다.
- `so101_pick_place`: 실행 중·완료 후 들어오는 적재 시작 신호는 무시하고, `/so101_pick_place/reset` 후에만 다시 시작합니다.
- Duckiebot(`/joint_*`)과 겹치지 않도록 SO-101 관절 토픽은 `/so101/joint_*`로 나눴습니다.

## 3. 디렉터리 구조

```
.
├─ README.md
├─ ros2_ws/src/duckie_sim/          ROS 2 패키지 (ament_python)
│  ├─ duckie_sim/
│  │  ├─ duckie_drive.py            R1 바퀴 제어 (cmd_vel → 차동구동 변환 → /joint_command)
│  │  ├─ duckie_led.py              R1 LED 서비스 (Trigger → /set_prim_attribute)
│  │  ├─ line_follower.py           R2 라인 추종·정지선 정지·라인 놓침 처리
│  │  ├─ grab_frame.py              R2 진단 도구 (카메라 1장 저장 + 검출 수치 출력)
│  │  └─ mission_manager.py         R6 미션 상태 기계 (도착 → LED green → 적재 → LED blue)
│  ├─ test/test_logic.py            ROS 없이 돌아가는 영상처리·상태 기계 단위 시험
│  ├─ package.xml, setup.py, setup.cfg
├─ isaac_sim/
│  ├─ scripts/make_track.py         R2 트랙(검은 라인 + 빨간 정지선) 생성 스크립트 (Script Editor용)
│  ├─ scripts/make_r3_props.py      R3 큐브·적재함 모형 생성
│  ├─ scripts/make_r6_scene.py      R6 Duckiebot 장면에 SO-101·큐브 배치
│  └─ scenes/                       Isaac Sim 장면(USD) — scenes/README.md 참고
├─ so101/                            R3 SO-101: FK·IK·경로점 설계, Pick-and-Place 노드, 경로점(JSON), logs/ (B-01~03 관절 명령 로그)
│                                    R4: teleop_convert.py·teleop_calib.json(변환식·보정값), so101_teleop_replay.py, so101_mode_mux.py, r4_data/(리더팔 녹화)
├─ lerobot/                          R5 ACT: Colab 학습 노트북·설정·로그, 실물 평가 기록(eval_report.md)·사진·영상
├─ media/                            시험 영상
└─ docs/
   ├─ environment_setup.md          실습실 PC(5.1 + WSL Humble), 예비 환경(6.2 + Pixi Jazzy) 설치·실행
   ├─ duckiebot_model.md            Duckiebot 치수·물리 설정과 근거
   ├─ test_records.md               시험 기록 (R1 확인, R2 A-01~A-04, R3 B-01~B-03)
   ├─ so101_waypoints.md            R3 경로점 표·보간 방식
   ├─ r4_teleop.md                  R4 변환식·보정값·모드 분리·시험 결과
   ├─ ai_usage.md                   AI 도구 활용·검증 내역 (B1)
   └─ images/
```

## 4. Isaac Sim 장면 준비

- Duckiebot 모델: Isaac Sim GUI에서 직접 만든 USD (`isaac_sim/scenes/duckiebot.usd`). 구조·치수는 [docs/duckiebot_model.md](docs/duckiebot_model.md)
- 트랙: 장면을 연 뒤 **Window > Script Editor**에 `isaac_sim/scripts/make_track.py` 내용을 붙여 넣고 Run. `/World/track`에 직선 → 왼쪽 90° 곡선(반경 0.5 m) → 직선, 정지선 중심 (1.30, 1.40) m가 생깁니다. 라인은 보이기만 하고 충돌은 없습니다(안내서 FAQ Q4).
- 조명 (R2 시험 조건): `/World/DistantLight` 끄기, `/Environment/defaultLight` Intensity 3000 · Exposure 0
- SO-101: 팀원이 URDF로 임포트한 `so101_r3.usd` + `so101_new_calib/` 폴더 (R3에서 추가 예정)

실행 (실습실 PC):
1. cmd 창에서 Isaac Sim을 내장 Humble 라이브러리로 실행 ([명령](docs/environment_setup.md#2-isaac-sim-실행-cmd))
2. `File > Open` → `duckiebot.usd` → ▶ Play
3. WSL Ubuntu 22.04에서 `ros2 topic list`로 `/duckie/camera/image_raw`, `/joint_command`, `/joint_states` 확인

## 5. Part A: Duckiebot 실행

### 빌드 (WSL Ubuntu 22.04, ROS 2 Humble)
```bash
# LED 서비스에 필요한 isaac_ros2_messages (한 번만)
git clone -b IsaacSim-5.1.0 --depth 1 https://github.com/isaac-sim/IsaacSim-ros_workspaces.git ~/IsaacSim-ros_workspaces
cd ~/IsaacSim-ros_workspaces/humble_ws && colcon build --packages-select isaac_ros2_messages

# 이 저장소의 패키지
cd <이 저장소>/ros2_ws
source /opt/ros/humble/setup.bash
source ~/IsaacSim-ros_workspaces/humble_ws/install/local_setup.bash
colcon build --packages-select duckie_sim
source install/local_setup.bash
```
> 시험(R1·R2)은 각 파일을 `python3 <파일>.py`로 직접 실행해서 했습니다. `colcon build` 후 `ros2 run`으로 실행하는 방법은 패키지 구조(setuptools 메타데이터·entry point)까지만 확인했고, 실습실 PC에서 빌드해 보는 것은 아직 하지 않았습니다.

### 노드 실행 (각각 새 터미널)
```bash
ros2 run duckie_sim duckie_drive        # 또는 python3 ros2_ws/src/duckie_sim/duckie_sim/duckie_drive.py
ros2 run duckie_sim duckie_led
ros2 run duckie_sim line_follower --ros-args -p v_forward:=0.15 -p v_slow:=0.06
```

### 모터 제어 테스트
```bash
# 고수준: 직진 0.1 m/s (바퀴 각 3.14 rad/s), Ctrl+C 후 0.5 s 안에 정지
ros2 topic pub -r 10 /duckie/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}, angular: {z: 0.0}}"
# 고수준: 제자리 반시계 회전 (왼쪽 −1.57, 오른쪽 +1.57 rad/s)
ros2 topic pub -r 10 /duckie/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0}, angular: {z: 1.0}}"
# 저수준: 왼쪽 바퀴만
ros2 topic pub -r 10 /duckie/wheel_left_cmd std_msgs/msg/Float64 "{data: 3.0}"
```

### LED 서비스 테스트
```bash
ros2 service call /duckie_led_control/red std_srvs/srv/Trigger
ros2 service call /duckie_led_control/green std_srvs/srv/Trigger
ros2 service call /duckie_led_control/blue std_srvs/srv/Trigger
ros2 service call /duckie_led_control/off std_srvs/srv/Trigger
```

### 라인 추종 (R2)
| 파라미터 | 값 | 뜻 |
|---|---|---|
| `roi_top` | 0.55 | 화면 높이 55% 아래만 라인 검출에 사용 (관심 영역) |
| `black_delta` | 40 | 관심 영역 밝기(HSV V)의 75% 값보다 40 이상 어두우면 라인 (상대 임계값) |
| `min_line_px` | 300 | 이만큼 있어야 "라인 있음" |
| `k_steer` | 0.004 rad/s/px | ω = −K·e, e = 라인 중심 x − 320 [px] |
| `v_forward` / `v_slow` | 0.15 / 0.06 m/s (시험값) | 직진 / 정지선이 보일 때 |
| `red_s_min`, `red_v_min`, 색상 | 120, 70, H 0~10·170~179 | 빨간 정지선 |
| `stop_y` | 0.80 | 정지선 중심이 화면 높이 80% 아래로 오면 정지 |
| `search_omega` / `search_timeout` | 0.6 rad/s / 6 s (실제 시계) | 라인을 놓치면 **전진 없이** 제자리 회전, 시간이 지나면 정지 |

검출 결과 보기: `ros2 run rqt_image_view rqt_image_view /duckie/line_debug`
카메라 1장 진단: `ros2 run duckie_sim grab_frame` (저장 위치는 환경변수 `GRAB_OUT_DIR`, 기본 `/mnt/c/Users/user/Downloads`, 없으면 현재 폴더)

단위 시험 (ROS 없이): `cd ros2_ws/src/duckie_sim && python3 -m pytest test/`

## 6. Part B-1: SO-101 시뮬레이션 실행

### 모델 검증 (팀원이 URDF로 임포트한 `so101_r3.usd`)
`so101_new_calib/configuration/so101_new_calib_physics.usd`를 직접 열어 URDF 원본과 대조했습니다.

| 항목 | 결과 |
|---|---|
| 고정 베이스 | `root_joint` (PhysicsFixedJoint, **Articulation Root**)가 `base_link`를 월드에 고정 |
| 관절 한계 | 아래 표의 URDF 값과 일치 (USD는 도 단위) |
| 드라이브 | 위치 제어(stiffness > 0), maxForce 10 = URDF effort 10, 최대 속도 572.96°/s = URDF 10 rad/s |

관절 표 (출처: [TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100) `Simulation/SO101/so101_new_calib.urdf`, 커밋 141aea7, 모두 revolute, 축은 링크 기준 z, 명령·상태 단위 rad):

| 순서 | 관절 | 하한 | 상한 |
|---|---|---|---|
| 1 | shoulder_pan | −1.9199 rad (−110°) | 1.9199 rad (110°) |
| 2 | shoulder_lift | −1.7453 rad (−100°) | 1.7453 rad (100°) |
| 3 | elbow_flex | −1.6900 rad (−96.8°) | 1.6900 rad (96.8°) |
| 4 | wrist_flex | −1.6581 rad (−95°) | 1.6581 rad (95°) |
| 5 | wrist_roll | −2.7439 rad (−157.2°) | 2.8412 rad (162.8°) |
| 6 | gripper | −0.1745 rad (−10°) | 1.7453 rad (100°) |

### 장면 준비
1. `so101_r3.usd` 옆에 `so101_new_calib/` 폴더(그 안에 `so101_new_calib.usd`와 `configuration/`)를 그대로 둡니다 (참조 경로가 상대 경로).
2. Script Editor에서 `isaac_sim/scripts/make_r3_props.py` 실행 → 빨간 큐브(3 cm, 20 g, 마찰 1.0)와 적재함 모형(Duckiebot 적재함과 같은 치수)
3. **Tools > Robotics > ROS 2 OmniGraphs > Joint States**: Graph Path `/Graph/ROS_SO101`, Publisher `/so101/joint_states`, Subscriber `/so101/joint_command`
4. 그래프의 **ROS2 Publish Joint State**와 **Articulation Controller** 대상 경로를 `/World/so101_new_calib/root_joint`로 지정 (Articulation Root가 `root_joint`에 있어서, 로봇 최상위 prim을 넣으면 `/so101/joint_states`가 발행되지 않았음)

확인: `ros2 topic echo /so101/joint_states --once` (관절 6개), `ros2 topic pub -t 5 -r 5 /so101/joint_command sensor_msgs/msg/JointState "{name: [shoulder_pan], position: [0.5]}"` → shoulder_pan 0.5 rad 도달 확인

### 경로점 설계 (`so101/plan.py`)
- `so101/fk.py`: USD의 관절 기준 좌표(localPos0·localRot0)로 순기구학 계산. 모든 관절 0°에서 위팔 수직·아래팔 수평, 그리퍼 끝 (0.391, 0, 0.227) m, shoulder_pan + 방향 = −y
- `so101/ik.py`: 그리퍼를 수직 아래로 세우는 역기구학 (scipy least_squares, wrist_flex는 한계에서 2° 여유)
- 그리퍼 기준점 `gripper_frame_link`는 **고정 턱 끝**임을 Isaac Sim에서 확인 → 큐브가 두 턱 사이에 오도록 고정 턱 끝 = 큐브 중심 − 2.2 cm × (턱 벌어지는 방향), 높이는 큐브 중심 − 7 mm
- 배치 (SO-101 base_link 기준): 큐브 중심 (0.05, −0.22, 0.015) m, 적재함 바닥 중심 (0.22, 0, 0.064) m. R6에서 Duckiebot이 정지선 앞(평균 0.175 m)에 멈췄을 때 적재함이 오는 자리와 같은 상대 위치
- 경로점 11개 (`so101/so101_waypoints.json`, rad): home → pre_grasp → grasp → 닫기 → lift → carry → over_cargo → release → 열기 → over_cargo → home. 모두 관절 한계 안, FK 재계산 위치 오차 2.5 mm 이하

경로점 관절각 표와 보간 방식: [docs/so101_waypoints.md](docs/so101_waypoints.md)

![SO-101 경로](docs/images/r3_waypoint_path.png)

### 실행
```bash
cd so101
python3 so101_pick_place.py --ros-args -p auto_start:=true              # 끝까지
python3 so101_pick_place.py --ros-args -p auto_start:=true -p stop_after:=4   # 4번 경로점에서 멈춤 (조정용)
ros2 service call /so101_pick_place/start std_srvs/srv/Trigger           # auto_start 없이 시작
```
- 경로점 사이는 관절 공간에서 smoothstep 보간 (2.5 s), 팔 5개 관절 오차 0.05 rad 이하이면 도착, 그리퍼 동작 후 1.5 s 대기
- 실행 중·완료 후 들어오는 시작 신호는 무시 (`/so101_pick_place/reset` 후에만 다시 시작). 끝나면 `/mission/loaded=True` 1회
- 관절 명령·측정값을 `so101_cmd_log_<시각>.csv`로 저장 (R3 관절 명령 로그)

**결과 (12-15)**: 같은 초기 조건 3회(B-01~B-03) 모두 큐브가 적재함 안에 놓임, 적재함 중심에서 6.7~11.3 mm, 1회 약 27.6 s. 시행착오와 자세한 값은 [시험 기록](docs/test_records.md#r3-so-101-경로점-pick-and-place-2026-12-15-실습실-pc-isaac-sim-51).

### R4 Leader arm 원격조작 (녹화 재생)
실습실 Isaac Sim PC에 리더팔을 직접 연결할 수 없어, 교수님 허락을 받아 Jetson에서 녹화한 리더팔 관절값(30 Hz)을 rad로 변환해 녹화 시간표대로 재생했습니다.

```
팔 관절:  q[rad] = sign × 각도[°] × π/180 + offset   (sign 모두 +1, offset 0, URDF 한계로 자름)
그리퍼:   q[rad] = −0.10 + (값/100) × (1.60 − (−0.10))
```
```bash
python3 so101/so101_mode_mux.py --ros-args -p mode:=teleop
python3 so101/so101_teleop_replay.py --ros-args -p csv:=so101/r4_data/r4_leader_calib.csv
ros2 service call /so101_mode/waypoint std_srvs/srv/Trigger   # 경로점 모드로 전환
```
결과: pan·elbow·lift·roll은 실물과 같은 타이밍에 비슷하게 움직였고, wrist_flex와 gripper는 거의 움직이지 않았습니다. 접힌 자세에서 그리퍼가 바닥에 눌린 것이 원인으로 보이며, 시간이 부족해 다시 실험하지 못했습니다. 실물·시뮬레이션 비교 영상: [`media/R4_calib_side_by_side.mp4`](media/R4_calib_side_by_side.mp4). 근거와 세부: [docs/r4_teleop.md](docs/r4_teleop.md)

## 7. Part B-2: 실물 SO-101 ACT

자세한 내용: [lerobot/README.md](lerobot/README.md)

| 항목 | 값 |
|---|---|
| 데이터셋 | `g6/so101_pick_g6_clean` (LeRobot 형식), **25 에피소드, 10,483 프레임, 25 fps**, 손목 카메라 `wrist` 640×480 |
| 정책 | ACT (`lerobot-train --policy.type=act`), 입력 `observation.state`(6) + `observation.images.wrist`, 출력 `action`(6), chunk_size 100, ResNet18 백본 |
| 학습 | LeRobot 0.4.4, Google Colab A100 40GB, batch 16, 100,000 스텝, lr 1e-5, 약 2시간 22분 |
| loss | 1.295 (1,424 스텝) → 0.148 (9,882) → 0.072 (29,691) → 0.055 (49,457) → **0.037 (100,000)** |
| 체크포인트 | 10,000 스텝마다 저장 (010000 ~ 100000) |

![ACT loss curve](docs/images/r5_act_loss_curve.png)

**데이터셋·모델 다운로드 링크** (Google Drive, 링크가 있는 모든 사용자 보기 가능)
- 데이터셋 `so101_pick_g6_clean.tar.gz` (약 71 MB): https://drive.google.com/file/d/1xfO_jRIh6IFWOlpUgZ6xcHZuK4tcRGwC/view
- 체크포인트 폴더 `act_so101_g6_ckpt` (스텝별 `pretrained_model` 약 200 MB): https://drive.google.com/drive/folders/1L3xYMKHmsxermkJJp4khL16jBDnYxpiu
- 학습 노트북 (Colab): https://colab.research.google.com/drive/11wE9pzJSLEWZzxmtTSw8TiJWoV_rRebI

**실물 평가 (12-15)**: 체크포인트 100,000, 제한 시간 30 s, 10회 — 학습 위치 3/5 (60%), 새 위치 0/5 (0%), 전체 3/10 (30%). 50,000 비교 3회는 1/3. 회차별 기록·실패 분석·사진·영상: [lerobot/eval_report.md](lerobot/eval_report.md)

**아직 비어 있는 것**: 보정·녹화(데이터 수집) 명령과 설정.

## 8. 통합 미션 실행

### 장면 (R6)
1. `duckiebot.usd`와 같은 폴더에 `so101_new_calib/` 폴더를 둡니다.
2. `duckiebot.usd`를 열고 Script Editor에서 `isaac_sim/scripts/make_r6_scene.py` 실행
   - SO-101을 참조로 추가: base 월드 (1.526, 1.195), 180° 회전 — R2 정지 위치 평균과 R3 큐브 놓인 위치 평균으로 계산해 큐브가 Duckiebot 적재함 중심 (1.299, 1.200)에 오게 함
   - 빨간 큐브: 월드 약 (1.476, 1.415, 0.015) (SO-101 base 기준 (0.05, −0.22) — R3와 같음)
   - R1 때 적재함 시험용으로 넣은 `/World/Cube`는 비활성화
3. SO-101 ROS 그래프를 R3와 같이 추가 (`/so101/joint_states`, `/so101/joint_command`, 대상 `/World/so101_new_calib/root_joint`)

### 실행 순서 (각각 새 터미널, Isaac Sim ▶ Play 후)
```bash
ros2 run duckie_sim duckie_drive
ros2 run duckie_sim duckie_led
python3 so101/so101_pick_place.py                      # auto_start 없이: /mission/load_start를 기다림
ros2 run duckie_sim line_follower --ros-args -p v_forward:=0.15 -p v_slow:=0.06 -p start_enabled:=false
ros2 run duckie_sim mission_manager                    # 마지막: LED off → line_follower 시작
```

### 신호 흐름
`mission_manager` → `/line_follower/restart` (출발) → `line_follower`가 정지선에서 `/mission/arrived=True` → LED **green** → `/mission/load_start=True` → `so101_pick_place` 경로점 실행 → `/mission/loaded=True` → LED **blue** → DONE.
주행 300 s, 적재 120 s(실제 시간)를 넘기면 FAILED(LED red, 정지). 상태는 `/mission/state`로 발행.

**빨간 큐브와 정지선 구분**: R6 배치에서는 빨간 큐브가 Duckiebot 카메라에 보일 수 있어, `line_follower`는 화면의 빨간 픽셀 중 **가장 큰 덩어리**만 정지선으로 사용합니다.

## 9. 시험 방법

시험 ID는 보고서 시험 기록표와 같습니다. 결과는 [docs/test_records.md](docs/test_records.md).

| 시험 ID | 초기 조건 (`/World/duckiebot` Translate, Rotate Z) | 기대 동작 |
|---|---|---|
| A-01 | (0, 0, 0), 0° | 라인을 벗어나지 않고 직선·곡선 주행, 정지선 앞 정지 |
| A-02 | (0, 0.03, 0), 0° — 라인 왼쪽 3 cm | 라인 위로 돌아와 주행, 정지선 앞 정지 |
| A-03 | (0, 0, 0), 15° — 비스듬히 | 라인 쪽으로 꺾어 올라탄 뒤 주행, 정지선 앞 정지 |
| A-04 | (0, 0, 0), 60° — 라인이 시야 밖 | SEARCH: 전진 없이 제자리 회전 → 라인을 찾으면 FOLLOW → 정지선 앞 정지 |
| A-05 (예정) | (0, 0, 0), −60° | 라인 반대쪽으로 회전 → 6 s 뒤 STOP (전진 없음) |
| B-01 ~ B-03 | SO-101·큐브 처음 위치 (■ Stop → ▶ Play), 같은 조건 3회 | 경로점으로 큐브를 집어 적재함 모형 안에 놓음, 그리퍼를 연 뒤에도 그대로 |

정지 위치 측정: 로봇이 멈춘 뒤 Play 상태에서 Script Editor로
`omni.physx.get_physx_interface().get_rigidbody_transformation("/World/duckiebot/body")`의 position·rotation을 읽어 정지선 (1.30, 1.40)과 비교합니다 ([코드](docs/test_records.md#정지-위치-측정-코드)).

ACT 평가 절차와 제한 시간: 팀에서 정한 뒤 [lerobot/README.md](lerobot/README.md)에 적습니다 (안내서 2.3절: 10회 이상, 학습 위치 + 새 위치, 성공 = 큐브가 상자 안 + 그리퍼가 떨어진 상태).

## 10. 팀원 및 역할

| 팀원 | 담당 역할 (구체적 작업·산출물) | 기여도(%) |
|---|---|---|
| 김세진 | Duckiebot 모델링·LED·바퀴 제어(R1), 라인 추종 노드 `line_follower.py`·시험 A-01~A-04(R2), SO-101 경로점 Pick-and-Place `so101_pick_place.py`·시험 B-01~B-03(R3), 리더팔 녹화 재생·모드 분리 `so101_teleop_replay.py`·`so101_mode_mux.py`(R4), GitHub 저장소·README | 40 |
| 김리윤 | 발표 대본 제작, 발표 | [ ] |
| 박시현 | 실물 SO-101 ACT 데이터 수집·학습·평가(R5), 통합 미션(R6) | [ ] |

기여도 합계는 100%이고 보고서·발표자료와 같은 값이어야 합니다.

## 참고 자료
- NVIDIA, Isaac Sim 5.1 Documentation — ROS and ROS 2 Installation, https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_ros.html (접속일: 2026-12-15)
- NVIDIA, IsaacSim-ros_workspaces (태그 IsaacSim-5.1.0, IsaacSim-6.2.0), https://github.com/isaac-sim/IsaacSim-ros_workspaces (접속일: 2026-12-15)
- Duckietown, dt-core `kinematics_node` (바퀴 반경 0.0318 m, 윤거 0.1 m), https://github.com/duckietown/dt-core (접속일: 2026-12-12)
- Hugging Face, LeRobot, https://github.com/huggingface/lerobot (접속일: 2026-12-15)
- TheRobotStudio, SO-ARM100, https://github.com/TheRobotStudio/SO-ARM100 (접속일: 2026-12-12)
