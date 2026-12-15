# Duckiebot 모델 (R1)

Isaac Sim GUI에서 기본 도형(Cube, Cylinder, Sphere)과 물리 설정으로 직접 만든 모델입니다 (안내서 FAQ Q1). 단위는 m.

## 치수 근거
- 바퀴 반경 r = **0.0318 m**, 윤거 L = **0.1 m**: Duckietown 공식 코드 [duckietown/dt-core](https://github.com/duckietown/dt-core) (`ente` 브랜치) `packages/robots/duckiebot/dagu_car/config/kinematics_node/default.yaml`의 `radius`, `baseline` 기본값
- 차동구동 변환식: 같은 저장소 `kinematics_node.py`의 식과 안내서 R1 식이 같음
  - ω_L = (v − L·ω/2) / r, ω_R = (v + L·ω/2) / r [rad/s]
- 차체·보조 바퀴·적재함·LED 위치는 위 바퀴 치수에 맞춘 설계값 (바퀴와 차체 사이 5 mm, 보조 바퀴 지름 = 차체 아랫면 높이, 적재함은 카메라·LED를 피해 뒤쪽)

## 구조
```
/World/duckiebot   (Xform, Articulation Root)
├─ body            (Xform, Rigid Body)
│  ├─ chassis      Cube 0.18 × 0.07 × 0.03, 위치 (0, 0, 0.045), Collider
│  ├─ caster       Sphere 반경 0.015, 위치 (−0.07, 0, 0.015), Collider
│  ├─ camera       Camera, 위치 (0.08, 0, 0.10)
│  ├─ led          Sphere 반경 0.008, 위치 (0.06, −0.025, 0.068), 충돌 없음, primvars:displayColor로 색 변경
│  └─ cargo        판 5장 (Collider만): 바닥 0.12 × 0.07 × 0.004 (−0.025, 0, 0.062), 벽 높이 0.04 → 안쪽 약 11 × 6 × 4 cm
├─ wheel_left      Cylinder 반경 0.0318, 높이 0.02, 위치 (0, 0.05, 0.0318), Rotate (90, 0, 0), Rigid Body + Collider
├─ wheel_right     같은 값, 위치 (0, −0.05, 0.0318)
└─ joints
   ├─ wheel_joint_left    Revolute, body0 = body, body1 = wheel_left, Axis Y, Limit −inf ~ inf
   └─ wheel_joint_right   같은 설정
```

## 물리 설정
| 항목 | 값 | 이유 |
|---|---|---|
| Angular Drive Stiffness | 0 | 위치를 붙잡지 않음 → 속도 제어 |
| Angular Drive Damping | 10000 | 목표 속도를 빠르게 따라감 |
| Target Velocity | 0 (ROS 2로 설정) | `/joint_command`의 velocity [rad/s] |
| 관절 한계 | −inf ~ inf | 처음에 ±90°가 들어가 바퀴가 90°만 돌고 약 5 cm 가다 멈췄음 → 기본값으로 되돌려 해결 |

확인한 방향: 두 바퀴 + 회전 = 전진(+x), 오른쪽 바퀴가 빠르면 위에서 볼 때 반시계(왼쪽) 회전 → ROS 규약(`angular.z` > 0 = 반시계)과 같음.

## 카메라
- 해상도 640×480, `rgb8`, 토픽 `/duckie/camera/image_raw`, frameId `duckie_camera`
- Isaac Sim 회전 칸은 Z를 먼저, X를 나중에 적용합니다. 앞(+x)을 보면서 아래로 숙이려면 Rotate (0, b, −90) 형태를 씁니다.
- R2 시험 장면(12-15 저장본)의 카메라 하향 각: **30°** (USD 회전 쿼터니언에서 계산, 높이 0.10 m, 초점거리 18.15 mm, 수평 조리개 20.955 mm → 수평 화각 60°, 세로 46.8°)
- 이 값으로 계산한 `stop_y` 0.80일 때 정지선까지 거리 0.182 m ↔ R2 실측 평균 0.175 m (차이 7 mm). 12-14 저장본(하향 10°)으로 처음 계산했을 때는 0.30 m로 잘못 예상했음

## ROS 2 그래프 (Isaac Sim Action Graph)
| 그래프 | 만드는 방법 | 역할 |
|---|---|---|
| Joint States | Tools > Robotics > ROS 2 OmniGraphs > Joint States, Articulation Root `/World/duckiebot`, Publisher·Subscriber 체크 | `/joint_states` 발행, `/joint_command` 구독 → Articulation Controller |
| Camera | Tools > Robotics > ROS 2 OmniGraphs > Camera, Camera Prim `/World/duckiebot/body/camera`, RGB | ROS2 Camera Helper topicName `duckie/camera/image_raw`, Render Product 640×480 |
| LED | Action Graph: On Playback Tick → ROS2 Service Prim | `/set_prim_attribute` 등 서비스 제공 |
