# Isaac Sim 장면

| 파일 | 내용 | 상태 |
|---|---|---|
| `duckiebot.usd` | Duckiebot + ROS 2 그래프(Joint States, Camera, LED Service Prim) + R2 트랙 + R2 조명 설정 (카메라 하향 30°) | 12-15 13:44 저장본 (R2 시험 장면) |
| `so101_r3.usd` | R3 장면: SO-101(참조) + 큐브·적재함 모형 + ROS 그래프 `/Graph/ROS_SO101` (`/so101/joint_states`, `/so101/joint_command`, 대상 `root_joint`) | 12-15 14:11 저장본 (B-01~03 시험 장면) |
| `so101_new_calib/` | 팀원이 URDF로 임포트한 SO-101 모델 (`so101_r3.usd`가 참조, `configuration/so101_new_calib_base.usd` 23 MB) | **레포에 없음** — 팀 드라이브 `g6_isaac`에서 받아 `so101_r3.usd` 옆에 두기 |

R6 통합 장면은 `duckiebot.usd`를 연 뒤 `../scripts/make_r6_scene.py`로 SO-101(참조)과 빨간 큐브를 추가해 만듭니다.

- Isaac Sim **5.1.0**에서 저장한 파일입니다. 6.x에서 만든 그래프를 5.1에서 열면 일부 노드가 동작하지 않았던 경험이 있어, 같은 버전에서 여는 것을 권장합니다.
- 트랙이 없으면 `../scripts/make_track.py`를 Script Editor에서 실행하면 같은 트랙이 다시 만들어집니다.
- 저장은 Stop 상태에서 합니다.
