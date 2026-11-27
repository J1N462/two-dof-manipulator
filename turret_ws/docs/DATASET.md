# 데이터셋 (DATASET) — turret_tools 흐름 요약

**이번 범위에서는 학습하지 않았다** (찍은 사진이 아직 없음). 지금 불 검출은 HSV(+ 색·모양 거르기)로 동작하고,
`fire.onnx`가 생기면 코드 수정 없이 YOLO로 바뀐다 (turret_perception README).
자세한 사용법은 [turret_tools README](../../turret_tools/README.md).

## 불 모형

- 그림: `turret_tools/assets/emoji/fire.png` (AI로 생성한 불 그림, **저장소에 없음**). 높이 0.15 m로 인쇄 (`12_make_fire_target.py`), 단색 판에 붙여 세움
- 헷갈리는 그림: `assets/emoji/negatives/` (Noto 이모티콘 8개, 저장소에 있음). 음성 샘플·오탐 시험용 (`prints/negatives_150mm.pdf`)

## 흐름 (나중에 사진을 찍은 뒤)

| 순서 | 도구 | 하는 일 | 결과 |
|---|---|---|---|
| 1 | `03_capture_dataset.py` | 시연 장소에서 촬영. `f` 불 모형, `n` 불 없는 장면(빨강·주황 물건, 조명) | `dataset/raw/<장소>/<세션>/` |
| 2 | `04_label_tool.py` | 상자 라벨 (노랑 = 제안, 초록 = 확정, `x` = 음성) | 세션 `labels/` |
| 3 | `13_synth_dataset.py` | 합성 학습 데이터 (배경 사진 + 그림, 라벨 자동) | `dataset/synth/<이름>/` |
| 4 | `05_build_dataset.py --synth` | 세션 단위로 train/val/test 나누기 (합성은 train에만) | `dataset/yolo/<이름>/data.yaml` |
| 5 | `06_train_yolo.py` | YOLO 학습 + ONNX 변환 (GPU·Colab) | `models/<이름>/fire.onnx` |
| 6 | `07_eval_detector.py --set-threshold` | 진짜 사진으로 평가, "불 없는 사진 오탐 0" 임계값 | `results/eval_*/report.md`, fire_model.yaml |

`dataset/`, `models/`, `results/`는 git 무시 대상. 모델을 바꾸면 `models/active/fire.onnx`(fire_model.yaml `model_path`).

## 시뮬에서 알게 된 것 (학습할 때 참고)

- HSV는 그늘·역광에서 불 그림 밝기가 V 118~127로 떨어져 못 잡았음 → **그늘·역광 사진을 꼭 포함** (turret_perception README)
- 불꽃 끝 가는 부분이 멀리서 빠져 상자가 그림보다 작게 잡혀 조준점이 0.3~0.4° 아래로 감 → 라벨은 그림 전체(가는 끝까지)로
- 비스듬히 본 판(30° 안팎), 2~3 m 거리, 화면 가장자리(어안 왜곡)를 포함할 것
- 사람 검출은 공개 COCO yolo11n(`models/yolo11n.onnx`, 첫 실행 때 받음). 불 모델과 같이 돌리면 CPU 부담 → ONNX 스레드 제한
