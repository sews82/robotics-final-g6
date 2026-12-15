# 시험 기록

성공한 시도만이 아니라 모든 시도를 적습니다 (안내서 2.3절).

## R1 기능 확인

| 항목 | 환경 | 방법 | 결과 |
|---|---|---|---|
| 고수준 직진 | 6.2 (12-12), 5.1 (12-15) | `/duckie/cmd_vel` linear.x 0.1 | 전진(+x) |
| 고수준 회전 | 6.2, 5.1 | `/duckie/cmd_vel` angular.z 1.0 | 위에서 볼 때 반시계 (ROS 규약과 같음) |
| 명령 끊김 시 정지 | 6.2, 5.1 | `ros2 topic pub` Ctrl+C | 0.5 s 안에 정지 (`duckie_drive` 시간 초과) |
| 좌우 바퀴 독립 구동 | — | `/duckie/wheel_left_cmd`만 발행 | 노드 단위 시험(가짜 ROS 모듈)에서 왼쪽 2.0 → `/joint_command` [2.0, 0.0] 확인. **Isaac Sim 화면 증빙 캡처 필요** |
| LED 색 전환 | 6.2, 5.1 | `/duckie_led_control/{red,green,blue,off}` | 세 색 전환, `success=True` |
| 카메라 영상 | 6.2 | `ros2 topic hz` | 약 46 Hz, 640×480 `rgb8` |
| 카메라 영상 | 5.1 | `ros2 topic hz` | 20.4 Hz |

기록할 값: 바퀴 반경 0.0318 m, 윤거 0.1 m, 명령 단위 m/s · rad/s, 바퀴 각속도 rad/s ([duckiebot_model.md](duckiebot_model.md)).

## R2 라인 추종 시험 (2026-12-15, 실습실 PC, Isaac Sim 5.1)

### 공통 조건
- 트랙: `isaac_sim/scripts/make_track.py` — 폭 4 cm 검은 라인, 직선 → 왼쪽 90° 곡선(반경 0.5 m) → 직선, 빨간 정지선 중심 (1.30, 1.40) m, 진행 방향 +y
- 조명: `/World/DistantLight` 끔, `/Environment/defaultLight` Intensity 3000 · Exposure 0
- 파라미터: `v_forward` 0.15, `v_slow` 0.06, `k_steer` 0.004, `roi_top` 0.55, `black_delta` 40, `stop_y` 0.80, `search_omega` 0.6, `search_timeout` 6.0
- 정지 위치: `/World/duckiebot/body` 강체 위치 (바퀴 축 중심)

![트랙 배치도](images/r2_track_top.png)

### 결과

| 시험 ID | 초기 조건 | 기대 동작 | 라인 이탈 | 정지 위치 (x, y) [m] | 정지선까지 [m] | 옆 오차 [m] | 방향 | 성공 여부 |
|---|---|---|---|---|---|---|---|---|
| A-01 | (0, 0), 0° | 주행 후 정지선 앞 정지 | 없음 | (1.2994, 1.2288) | 0.171 | −0.001 | 90.0° | 성공 |
| A-02 | (0, 0.03), 0° | 라인으로 복귀 후 정지 | 없음 | (1.2994, 1.2224) | 0.178 | −0.001 | 90.0° | 성공 |
| A-03 | (0, 0), 15° | 라인에 올라탄 뒤 정지 | 없음 | (1.2994, 1.2215) | 0.179 | −0.001 | 90.0° | 성공 |
| A-04 | (0, 0), 60° (라인이 시야 밖) | 전진 없이 회전해 라인 찾기 → 주행 → 정지 | SEARCH 4.92 s (실제 시간) 후 다시 찾음 | (1.2994, 1.2283) | 0.172 | −0.001 | 90.0° | 성공 |

**요약 (4회)**: 정지선까지 거리 평균 0.175 m, 범위 7.3 mm, 표준편차 3.8 mm. 옆 오차 4회 모두 −1 mm, 방향 4회 모두 90.0°.
도킹 허용 범위 안에 들었는지는 SO-101 배치(R3·R6) 후 허용 오차를 정해 판정합니다.

### 상태 로그
```
A-02  None → FOLLOW  (바닥 V 231, 임계 V 191, 검은 px 34243)
      FOLLOW → ARRIVED (바닥 V 243, 임계 V 203, 빨간 px 78561, red_y 0.8014)
A-03  None → FOLLOW  (바닥 V 231, 임계 V 191, 검은 px 30638)
      FOLLOW → ARRIVED (바닥 V 243, 임계 V 203, 빨간 px 78578, red_y 0.8014)
A-04  None → SEARCH  (바닥 V 231, 임계 V 191, 검은 px 0)
      SEARCH → FOLLOW  (4.92 s 뒤, 바닥 V 232, 임계 V 192, 검은 px 626)
```
A-01의 상태 로그는 남기지 않았습니다.

- `ARRIVED`는 `red_y`가 기준 0.80을 처음 넘은 프레임에서 일어났습니다 (정지선을 늦게 알아본 것이 아님).
- 같은 트랙에서도 바닥 밝기가 231(출발) → 243(정지선 앞)으로 달라졌고, 상대 임계값이 191 → 203으로 따라갔습니다.
- A-04에서 SEARCH 동안 로봇은 전진하지 않고 제자리에서 회전했습니다 (화면 녹화로 확인).

### 영상처리 조건을 정한 과정
| 단계 | 바닥 V (중앙값) | 라인 V | 결과 |
|---|---|---|---|
| 처음 (조명 2개: 9424.8 + 3000·Exposure 1.5) | 254 | 최소 158 | 고정 임계값 V ≤ 70으로 라인 0 px → 출발 직후 SEARCH |
| `/World/DistantLight` 끔 | 249 | 최소 99 | 여전히 0 px |
| `defaultLight` Exposure 1.5 → 0 | 231 | 최소 46 | 고정 임계값으로 1,469 px (라인 가장자리만, 아래 그림) |
| 상대 임계값 (75% 값 − 40) 적용 | 231 | — | 라인 전체 검출, 라인 중심 x = 320.1 (오차 +0.1 px) |

라인 가운데에 조명 반사(밝은 얼룩)가 생겨 검은 라인 일부가 밝게 찍혔습니다. 왼쪽은 카메라 원본, 오른쪽은 고정 임계값(V ≤ 70)으로 검출한 결과(하늘색 = 라인으로 판단한 픽셀)입니다. 이 때문에 바닥 밝기 기준의 상대 임계값으로 바꿨습니다.

| 카메라 원본 | 고정 임계값 V ≤ 70 검출 |
|---|---|
| ![raw](images/r2_frame_raw.png) | ![debug](images/r2_frame_debug_fixed70.png) |

### 정지 위치 측정 코드
로봇이 멈춘 뒤 Play 상태 그대로 Isaac Sim Script Editor에서 실행:
```python
import math
from omni.physx import get_physx_interface
r = get_physx_interface().get_rigidbody_transformation("/World/duckiebot/body")
p, q = r["position"], r["rotation"]
x, y = p[0], p[1]
try:
    qx, qy, qz, qw = q.x, q.y, q.z, q.w
except AttributeError:
    qx, qy, qz, qw = q[0], q[1], q[2], q[3]
yaw = math.degrees(math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)))
print(f"x={x:.3f} m, y={y:.3f} m, yaw {yaw:.1f} deg | to stop line {1.40 - y:.3f} m, lateral {x - 1.30:+.3f} m")
```

### 영상
- A-01: [`media/R2_A01_line_follow.mp4`](../media/R2_A01_line_follow.mp4) (원본 1440×900 55 MB를 1280×800으로 압축, 편집·배속 없음)
- A-04 (라인 놓침 → 다시 찾기): 팀 구글 드라이브 `g6_isaac` 폴더 (12-15 12:34 녹화, 26 MB)

## R3 SO-101 경로점 Pick-and-Place (2026-12-15, 실습실 PC, Isaac Sim 5.1)

### 공통 조건
- 모델: 팀원이 URDF로 임포트한 `so101_r3.usd` (고정 베이스), ROS 그래프 `/so101/joint_states`, `/so101/joint_command`
- 소품: `isaac_sim/scripts/make_r3_props.py` — 큐브 3 cm · 20 g · 마찰 1.0, 중심 (0.05, −0.22, 0.015) m / 적재함 모형 바닥 중심 (0.22, 0, 0.064) m, 안쪽 6.2 × 11.2 cm, 벽 높이 4 cm (SO-101 base_link 기준)
- 경로점: `so101/so101_waypoints.json` (11개, 고정 턱–큐브 거리 2.6 cm), 보간 2.5 s smoothstep, 도착 판정 0.05 rad
- 초기 조건: 매번 ■ Stop → ▶ Play (큐브·팔 처음 위치) 후 `python3 so101_pick_place.py --ros-args -p auto_start:=true`
- 큐브 최종 위치: 끝난 뒤 `get_rigidbody_transformation("/World/r3_props/cube")`를 base_link 기준으로 변환
- 성공 기준: 큐브 중심 x 0.189~0.251, y −0.056~0.056 (적재함 안쪽), 그리퍼를 연 뒤에도 적재함 안에 그대로 있음 (z = 0.079이면 바닥에 놓인 상태)

### 결과

| 시험 ID | 관절 명령 로그 | 도착 시간 초과 | 소요 시간 | 큐브 최종 위치 (x, y, z) [m] | 적재함 중심에서 | 성공 여부 |
|---|---|---|---|---|---|---|
| B-01 | [`B-01_...135645.csv`](../so101/logs/B-01_so101_cmd_log_20261215_135645.csv) | 없음 | 27.5 s | (0.228, −0.008, 0.079) | 11.3 mm | 성공 |
| B-02 | [`B-02_...140021.csv`](../so101/logs/B-02_so101_cmd_log_20261215_140021.csv) | 없음 | 27.6 s | (0.230, −0.001, 0.079) | 10.0 mm | 성공 |
| B-03 | [`B-03_...140118.csv`](../so101/logs/B-03_so101_cmd_log_20261215_140118.csv) | 없음 | 27.6 s | (0.223, −0.006, 0.079) | 6.7 mm | 성공 |

**요약 (3회)**: 3/3 성공. 큐브 최종 위치 x 0.223~0.230 m, y −0.008~−0.001 m (범위 각 7 mm), 적재함 중심에서 6.7~11.3 mm. 큐브 면과 안쪽 벽 사이는 최소 6 mm (B-02, +x 쪽 벽: 0.251 − (0.230 + 0.015)) — +x 쪽으로 치우치는 경향이 있어 여유가 작음. 3회 모두 z = 0.079 m로 적재함 바닥에 평평하게 놓임. `/mission/loaded=True` 3회 발행.
큐브는 그리퍼로 집어 옮겼습니다 (순간이동 아님 — 관절 명령 로그와 화면 녹화: 팀 구글 드라이브 `Isaac` 폴더, 12-15 14:02 녹화 26 MB).

### 시행착오
| 시도 | 문제 | 원인 | 조치 |
|---|---|---|---|
| 1 | `/so101/joint_states` 발행 안 됨 | Articulation Root가 로봇 최상위가 아니라 `root_joint`에 있음 | 그래프 노드 대상 경로를 `/World/so101_new_calib/root_joint`로 |
| 2 | 경로점 3에서 도착 시간 초과 (오차 0.139 rad), 고정 턱이 큐브 윗면에 얹힘 (기준점 높이 0.035 m) | `gripper_frame_link`를 두 턱 가운데로 가정 → 실제로는 고정 턱 끝 | 고정 턱 끝 = 큐브 중심 − 2.2 cm × 턱 벌어지는 방향, 높이 −7 mm로 IK 다시 풀기 |
| 3 | 고정 턱 끝이 큐브 옆면에 붙음 | 거리 여유 부족 | 2.2 → 2.6 cm (화면 확인 후 확정) |

## R6 (I-01)
진행 후 기록합니다.

## R5 ACT
학습 기록은 [lerobot/README.md](../lerobot/README.md). 실물 평가 기록표(10회 이상)는 팀 기록을 받아 채웁니다.
