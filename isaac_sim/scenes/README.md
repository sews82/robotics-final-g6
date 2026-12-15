# Isaac Sim 장면

| 파일 | 내용 | 상태 |
|---|---|---|
| `duckiebot.usd` | Duckiebot + ROS 2 그래프(Joint States, Camera, LED Service Prim) + R2 트랙 + R2 조명 설정 | **실습실 PC 최신본(12-15)으로 추가 필요** |
| `so101_r3.usd` + `so101_new_calib/` | 팀원이 URDF로 임포트한 SO-101 (참조 구조라 폴더째 필요) | R3에서 추가 |

- Isaac Sim **5.1.0**에서 저장한 파일입니다. 6.x에서 만든 그래프를 5.1에서 열면 일부 노드가 동작하지 않았던 경험이 있어, 같은 버전에서 여는 것을 권장합니다.
- 트랙이 없으면 `../scripts/make_track.py`를 Script Editor에서 실행하면 같은 트랙이 다시 만들어집니다.
- 저장은 Stop 상태에서 합니다.
