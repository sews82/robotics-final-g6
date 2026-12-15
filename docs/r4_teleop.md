# R4 Leader arm 원격조작 (녹화 재생 방식)

## 방식과 이유
- 실습실 Isaac Sim PC에는 리더팔을 USB로 바로 연결할 수 없었고, Jetson과 Isaac Sim PC는 같은 네트워크가 아니었습니다.
- 교수님 허락을 받아 **Jetson에서 리더팔 관절값을 30 Hz로 녹화**하고, Isaac Sim PC에서 **녹화 시간표 그대로 재생**하는 방식으로 검증했습니다. 실시간 원격조작은 아닙니다.

| 녹화 파일 | 길이 | 내용 |
|---|---|---|
| `so101/r4_data/r4_leader_calib.csv` | 70.5 s, 2,115 샘플 | 관절을 하나씩 움직임 (방향 확인용) |
| `so101/r4_data/r4_leader_demo.csv` | 24.0 s, 720 샘플 | 팔을 펴고 그리퍼를 세 번 여닫는 동작 |

열: `t`, `shoulder_pan.pos` … `wrist_roll.pos` [deg], `gripper.pos` [0~100] — LeRobot 0.7.0 `SO101Leader`(`use_degrees=True`)의 `get_action()` 출력 그대로.

## 보정·변환식 (`so101/teleop_convert.py`, `so101/teleop_calib.json`)
```
팔 관절:  q[rad] = sign × 각도[°] × π/180 + offset[rad]   → URDF 관절 한계 안으로 자름
그리퍼:   q[rad] = closed + (값/100) × (open − closed)
```
| 관절 | sign | offset [rad] | 한계 [rad] |
|---|---|---|---|
| shoulder_pan | +1 | 0 | ±1.91986 |
| shoulder_lift | +1 | 0 | ±1.74533 |
| elbow_flex | +1 | 0 | ±1.69 |
| wrist_flex | +1 | 0 | ±1.65806 |
| wrist_roll | +1 | 0 | −2.74385 ~ 2.84121 |
| gripper | closed −0.10, open 1.60 | | |

근거
- LeRobot 리더팔의 0°는 보정 때 기록한 움직임 범위의 가운데이고, `so101_new_calib` 모델도 0점이 범위 가운데입니다 (SO-ARM100 `Simulation/SO101/README.md`). 그래서 offset 0에서 시작했습니다.
- 녹화 첫 자세(접힌 자세: lift −104.5°, elbow 91.7°, wrist_flex 76.1°)를 순기구학(`so101/fk.py`)에 넣어 lift·elbow·wrist_flex의 sign 8가지 조합을 비교했을 때, **모두 +1일 때만** 그리퍼 끝이 바닥 높이(z ≈ 0)에 놓인 접힌 자세가 나왔습니다. 다른 조합은 바닥 아래(z < −0.04 m)이거나 팔이 위로 솟았습니다.
- 그리퍼 closed −0.10 rad는 R3에서 큐브를 잡을 때 쓴 값입니다.
- 리더팔 범위가 시뮬레이션 한계보다 넓어 잘리는 구간이 있습니다: calib 파일에서 shoulder_lift 최대 5.6°, wrist_flex 8.1°, wrist_roll 8.5° 초과. 접힌 자세의 shoulder_lift(−104.5°)가 −100° 한계 밖이라 이 자세 동안 계속 잘립니다.

## 노드
| 파일 | 역할 |
|---|---|
| `so101/so101_teleop_replay.py` | CSV → rad 변환 → `/so101/teleop_cmd` (50 Hz, 샘플 사이 선형 보간). 시작 시 현재 자세에서 첫 샘플까지 2 s smoothstep 이동. `speed` 파라미터로 배속. 명령·측정값을 `teleop_<파일>_<시각>.csv`로 저장 |
| `so101/so101_mode_mux.py` | `waypoint` / `teleop` 중 **선택된 한 쪽 명령만** `/so101/joint_command`로 전달, 다른 쪽은 버림. `/so101_mode/waypoint`, `/so101_mode/teleop` 서비스로 전환, `/so101/mode` 발행 |

실행
```bash
python3 so101/so101_mode_mux.py --ros-args -p mode:=teleop
python3 so101/so101_teleop_replay.py --ros-args -p csv:=so101/r4_data/r4_leader_calib.csv
# 경로점 모드: R3 노드를 mux 쪽으로
python3 so101/so101_pick_place.py --ros-args -p cmd_topic:=/so101/waypoint_cmd
ros2 service call /so101_mode/waypoint std_srvs/srv/Trigger
```

## 시험 결과 (12-15, 실습실 PC, Isaac Sim 5.1)
- 가짜 데이터 단위 시험 (`so101/test_r4_stub.py`, ROS 없이): 변환식, 준비 이동, 시간표 재생(t = 10.0 s 보간값 일치), 끝난 뒤 자세 유지, 재시작, 모드 분리(선택 안 된 쪽 명령 버림) 6개 통과.
- Isaac Sim 재생 (calib 파일): 실물 영상과 나란히 붙인 영상 `media/R4_calib_side_by_side.mp4`로 비교.

| 관절 | 녹화 구간 | 결과 |
|---|---|---|
| shoulder_pan | 3~14 s | 같은 타이밍에 좌우로 회전 |
| elbow_flex | 19~28 s | 팔이 위로 펴졌다가 다시 접힘 |
| shoulder_lift | 32~41 s | 위팔이 세워짐 |
| wrist_flex | 44~49 s | **거의 움직이지 않음** |
| gripper | 52~55 s | **거의 움직이지 않음** |
| wrist_roll | 57~66 s | 그리퍼가 회전 |

- 시뮬레이션 화면의 프레임 간 변화량도 44~55 s 구간에서 0에 가까웠습니다.
- 원인 추정: 접힌 자세에서 순기구학으로 계산한 그리퍼 끝 높이가 z = −1.8 cm로 바닥 아래입니다. 그리퍼가 바닥에 눌려 걸린 상태에서 드라이브 힘(maxForce 10)으로 빠져나오지 못한 것으로 보입니다. **시간이 부족해 다시 실험하지 못했습니다.** 개선안: 접힌 구간의 wrist_flex 명령을 바닥에 닿지 않는 값으로 제한하거나, 손목·그리퍼 드라이브 힘을 올림.
- 영상 싱크: 실물 영상(70.1 s)은 녹화(70.5 s)와 동시에 시작한 것으로 보고 0 s에 맞췄습니다. 손으로 들고 찍어 자동 싱크는 정확하지 않았습니다. 시뮬레이션 영상은 동작 구간이 맞도록 1 s 늦췄습니다.
- Isaac Sim에서 mux 모드 전환을 실행한 기록은 이 문서 작성 시점에 없습니다.
- 지연·오차 정량 비교는 재생 로그(`teleop_*.csv`)를 받으면 추가합니다.
