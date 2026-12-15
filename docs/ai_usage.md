# AI 도구 활용·검증 내역 (B1)

안내서 기준: 사용량이 아니라 **검증 과정의 질**로 평가합니다. AI(Claude)가 제안한 코드·값·설명을 팀이 어떻게 확인했는지 적습니다.

| # | AI가 제안·작성한 것 | 검증 방법 | 결과 |
|---|---|---|---|
| 1 | Duckiebot 바퀴 반경·윤거 값 | Duckietown 공식 저장소 dt-core의 `kinematics_node/default.yaml` 원본과 대조 | r = 0.0318 m, L = 0.1 m 확인, 변환식도 `kinematics_node.py`와 같음 |
| 2 | `duckie_drive.py`, `duckie_led.py` | 가짜 ROS 모듈로 단위 시험(직진 0.1 m/s → 바퀴 3.1447 rad/s, 회전, 시간 초과 정지, 서비스 실패 경로) 후 Isaac Sim에서 실제 동작 확인 | 통과 |
| 3 | 바퀴가 약 5 cm 가다 멈추는 원인 | 관절 Property에서 한계값 확인 | 관절 생성 때 들어간 ±90° 한계가 원인 → 기본값(−inf/inf)으로 해결 |
| 4 | 카메라 회전값 | 카메라 시점 화면으로 방향을 직접 보고, 회전 적용 순서(Z 먼저)를 반영해 다시 계산 | 처음 값은 옆을 봄 → (0, b, −90) 형태로 수정 |
| 5 | 6.2 → 5.1 이전 후 `/joint_states`가 안 나오는 원인 | 토픽 목록에서 받는 쪽(`/joint_command`)은 있고 보내는 쪽만 없는 것을 근거로 그래프 발행 노드 문제로 좁힘 | 5.1 메뉴로 그래프를 다시 만들어 해결 |
| 6 | LED 서비스 메시지 형식 | IsaacSim-ros_workspaces `IsaacSim-5.1.0` 태그의 `SetPrimAttribute.srv` 원본과 `duckie_led.py`의 칸 이름 대조 | `path`, `attribute`, `value` → `success`, `message` 일치 |
| 7 | 라인 추종 노드 `line_follower.py` | 합성 영상 13가지 상황 단위 시험 → Isaac Sim 주행 | 처음 실제 주행에서 출발 직후 회전(SEARCH) 발생 |
| 8 | 위 7번 실패 원인 | 진단 도구 `grab_frame.py`로 실제 카메라 영상의 밝기 분포를 측정, 장면 USD 파일을 직접 열어 조명 값 확인 | 조명 2개 겹침으로 과다 노출(바닥 V 254, 라인 V 158) → 조명 조정 + 상대 임계값으로 변경, 이후 4회 시험 모두 성공 |
| 9 | 정지 위치 예상값 (정지선 약 0.30 m 앞) | 시험 4회 실측 + ARRIVED 순간의 `red_y` 로그 | 실측 0.175 m. `red_y`는 기준 0.80을 넘은 첫 프레임 → 검출 지연이 아니라 **AI의 카메라 모델 가정이 틀렸음**. 보고서에는 실측값 사용 |
| 10 | Ctrl+C 때 나는 `publisher's context is invalid` 에러 | 로그로 종료 순서 문제임을 확인 | 통신이 열려 있을 때만 정지 명령을 보내도록 수정, 단위 시험 재통과 |
