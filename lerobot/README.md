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
| 유효 에피소드 수, 큐브 위치별 에피소드 수 | **팀 기록 필요** | |
| 다운로드 | `so101_pick_g6_clean.tar.gz` 약 71 MB — https://drive.google.com/file/d/1xfO_jRIh6IFWOlpUgZ6xcHZuK4tcRGwC/view (공유 설정 필요) | |

## 학습
| 항목 | 값 |
|---|---|
| LeRobot | 0.4.4 (Jetson과 같은 버전으로 맞춤) |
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
- 체크포인트 폴더: https://drive.google.com/drive/folders/1L3xYMKHmsxermkJJp4khL16jBDnYxpiu (공유 설정 필요)
- 실물 실행 때는 `<스텝>/pretrained_model` 폴더를 통째로 Jetson에 옮겨 `--policy.path=<그 폴더>`로 지정합니다. 카메라는 녹화 때와 같이 이름 `wrist`, 640×480, 25 fps여야 합니다.
- 노트북 메모: 30,000 / 50,000 / 100,000 체크포인트를 실물에서 비교할 계획

## 팀 기록이 필요한 것
- [ ] 보정(calibration) 명령과 설정
- [ ] 녹화 명령과 설정 (에피소드 길이, 리셋 시간)
- [ ] 큐브 위치 계획: 학습 위치 목록과 위치별 에피소드 수, 평가용 새 위치
- [ ] 실물 실행 명령, 평가에 쓴 checkpoint
- [ ] 평가 기록표 (10회 이상, 학습 위치 + 새 위치, 제한 시간)

| 시도 | 위치 (학습/새) | checkpoint | 결과 (성공/실패) | 실패 유형 | 소요 시간 |
|---|---|---|---|---|---|
| 1 | | | | | |
