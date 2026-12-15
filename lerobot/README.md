# R5 실물 SO-101 ACT 모방학습

## 파일
| 파일 | 내용 |
|---|---|
| `so101_act_train_colab.ipynb` | Colab 학습 노트북 (설치 → 데이터 확인 → 학습 → 진행 표시·드라이브 백업 → 이어서 학습). 실행 결과 출력 포함 |
| `train_config_100000.json` | 100,000 스텝 체크포인트의 `train_config.json` (학습 설정 전체) |
| `policy_config_100000.json` | 같은 체크포인트의 `config.json` (ACT 정책 설정) |
| `train_progress_log.txt` | 노트북 ⑥ 셀 출력 (약 2분 간격 진행·loss) |
| `loss_points.csv` | 위 로그에서 뽑은 (step, loss) 71개 → `docs/images/r5_act_loss_curve.png` |

## 데이터셋
| 항목 | 값 | 출처 |
|---|---|---|
| 이름 | `g6/so101_pick_g6_clean` (LeRobot 형식) | `train_config.json` |
| 에피소드 / 프레임 | 25 / 10,483 | 노트북 ④ 셀 출력 |
| fps | 25 | 노트북 ④ 셀 출력 |
| 카메라 | 손목 카메라 1대, 이름 `wrist`, 640×480 | 노트북 ④ 셀 출력, `config.json` |
| 상태·행동 | `observation.state` 6차원, `action` 6차원 | `config.json` |
| 큐브 위치 | 학습 위치 1~5번 × 각 5 에피소드 = 25 (평가 전용 새 위치 A·B는 녹화 안 함), 상자 7×7 cm 고정 | [eval_report.md](eval_report.md) 1절·그림 1 |
| 다운로드 | `so101_pick_g6_clean.tar.gz` 약 71 MB — https://drive.google.com/file/d/1xfO_jRIh6IFWOlpUgZ6xcHZuK4tcRGwC/view | |

## 학습
| 항목 | 값 |
|---|---|
| LeRobot | 학습 0.4.4 (Colab). 실물 실행은 Jetson의 LeRobot 0.7.0 `lerobot-rollout` (eval_report.md) |
| 실행 장치 | Google Colab, NVIDIA A100-SXM4-40GB |
| 정책 | ACT, ResNet18 백본(ImageNet 가중치), chunk_size 100, n_action_steps 100, dim_model 512, 인코더 4층·디코더 1층, VAE 사용(latent 32, kl_weight 10) |
| 최적화 | AdamW, lr 1e-5 (백본도 1e-5), weight decay 1e-4, grad clip 10 |
| batch / 스텝 | 16 / 100,000 (약 152.6 epoch) |
| 시간 | 2시간 22분 03초 (약 11.7 step/s) |
| 영상 증강 | 사용 안 함 (`image_transforms.enable: false`) |
| 체크포인트 | 10,000 스텝마다 → 드라이브 `robotics/act_so101_g6_ckpt/<스텝>/pretrained_model` |

학습 명령 (노트북 ⑤ 셀):
```bash
pip install "lerobot==0.4.4"
pip uninstall -y transformers   # Colab에 미리 깔린 transformers 5.x가 LeRobot 0.4.4와 충돌해 삭제
HF_HUB_OFFLINE=1 lerobot-train \
  --dataset.repo_id=g6/so101_pick_g6_clean \
  --dataset.root=/content/data/so101_pick_g6_clean \
  --policy.type=act --policy.device=cuda --policy.push_to_hub=false \
  --output_dir=/content/outputs/act_so101_g6 --job_name=act_so101_g6 \
  --steps=100000 --batch_size=16 --save_freq=10000 --num_workers=8
```

![loss curve](../docs/images/r5_act_loss_curve.png)

| 스텝 | loss |
|---|---|
| 1,424 | 1.295 |
| 9,882 | 0.148 |
| 29,691 | 0.072 |
| 49,457 | 0.055 |
| 100,000 | 0.037 |

## 모델 다운로드
- 체크포인트 폴더: https://drive.google.com/drive/folders/1L3xYMKHmsxermkJJp4khL16jBDnYxpiu
- 실물 실행 때는 `<스텝>/pretrained_model` 폴더를 통째로 Jetson에 옮겨 `--policy.path=<그 폴더>`로 지정합니다. 카메라는 녹화 때와 같이 이름 `wrist`, 640×480, 25 fps여야 합니다.
- 노트북 메모: 30,000 / 50,000 / 100,000 체크포인트를 실물에서 비교할 계획

## 실물 평가 (2026-12-15) — 자세한 기록: [eval_report.md](eval_report.md)

| 항목 | 값 |
|---|---|
| 체크포인트 | 100,000 (본 평가 10회), 50,000 (비교 3회) |
| 실행 | Jetson, LeRobot 0.7.0 `lerobot-rollout --strategy.type=base`, 손목 카메라 `wrist` 640×480 25 fps |
| 제한 시간 | 30 s (`--duration=30`), 매 회차 `--return_to_initial_position=true` |
| 성공 기준 | 큐브가 상자 안 + 그리퍼가 큐브에서 떨어짐, 실행 중 사람 개입 없음 |

| 구분 | 성공 / 시도 | 성공률 |
|---|---|---|
| 학습 위치 (1~5번) | 3 / 5 | 60% |
| 새 위치 (A·B) | 0 / 5 | 0% |
| **전체** | **3 / 10** | **30%** |

실행 명령:
```bash
lerobot-rollout --strategy.type=base --policy.path=<체크포인트>/pretrained_model \
  --robot.type=so101_follower --robot.port=/dev/ttyACM1 --robot.id=follower_g6 \
  --robot.cameras="{ wrist: {type: opencv, index_or_path: 0, width: 640, height: 480, fps: 25} }" \
  --robot.disable_torque_on_disconnect=false --task="Pick up the cube and put it in the box" \
  --duration=30 --fps=25 --return_to_initial_position=true --display_data=false
```
- LeRobot 0.7.0에서는 `lerobot-record`가 `--policy.path`를 받지 않아 `lerobot-rollout`을 사용
- follower·leader 포트(`/dev/ttyACM0`, `/dev/ttyACM1`)는 USB 연결 순서에 따라 바뀜

주요 실패 원인 (eval_report.md 4절): 시작 화면에 큐브가 안 보이는 위치(5번, B), 새 위치에서 가까운 학습 위치로 끌려감, 평가 중 시작 자세가 조금씩 틀어짐. 50,000 체크포인트도 같은 위치에서 1/3로, 100,000보다 낫지 않았음.

영상: [eval_videos/](eval_videos/) (휴대폰 촬영, 1280×720으로 줄이고 소리 뺌)

![4회차 성공](eval_images/fig10_trial4_success_sequence.jpg)

## 팀 기록이 더 필요한 것
- [ ] 보정(calibration) 명령과 설정
- [ ] 녹화(데이터 수집) 명령과 설정 (에피소드 길이, 리셋 시간), 25개 외에 버린 에피소드가 있었다면 그 수 (`clean` 데이터셋의 정리 기준)
- [ ] `eval_videos/precheck_1·2.mp4`가 사전 점검 영상이 맞는지
