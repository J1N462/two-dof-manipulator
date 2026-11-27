# turret_perception — 불 검출

`fire_detector` 노드. 검출기 설정은 turret_tools `config/fire_model.yaml`을 그대로 읽는다.
`model_path`의 `fire.onnx`가 **없으면 HSV, 있으면 YOLO(ONNX Runtime)** 로 자동 전환 (turret_tools `make_fire_detector`). 지금은 모델이 없어 HSV.

| 토픽 | 내용 |
|---|---|
| `/turret/fire/detections` | `vision_msgs/Detection2DArray` 이 프레임의 후보 전부 (원본 화소, header = 영상 시각) |
| `/turret/fire/confirmed` | 같은 자리 근처에서 N프레임(`confirm_frames`, 기본 5) 연속 보인 목표 1개, 없으면 빈 배열 |
| `/turret/fire/proc_ms` | 프레임당 처리 시간 |
| `/turret/persons` | 사람 (COCO yolo11n, 따로 도는 스레드, 최대 5 Hz, ONNX 2스레드). 모델이 없으면 안 냄 → 안전 노드가 레이저를 막음 |
| `/turret/fire/debug_image` | 구독자가 있을 때만. 노랑 = 후보, 초록 = 확인된 목표, 빨강 = 색·모양으로 걸러짐 |

어안 왜곡은 여기서 펴지 않는다. 원본 화소를 내고 `aim_solver`가 camera_info로 편다 (`intrinsics.py`: CameraInfo·yaml → turret_tools 형식).

## HSV 후보 거르기 (학습 전 임시)

색만 보면 빨강·주황 물체를 다 잡는다 (turret_tools README "한계"). 그래서 HSV일 때만 상자 안 '불 색 화소'의 구성과 모양으로 한 번 더 거른다.
기준은 그림 파일에서 잰 값 (`config/perception.yaml` `hsv_filter.*`):

| 그림 | 노랑(H 20~35) | 빨강(H 0~8) | 가로/세로 |
|---|---|---|---|
| fire.png (AI 불 그림) | 0.20 | 0.35 | 0.84 |
| fire_noto.png | 0.23 | 0.12 | 0.79 |
| negatives 8개 (고추·장미·사과·딸기·풍선·경광등·정지 표지·소화기) | 0.00~0.03 | 0.54~1.00 | 0.42~9.2 |
| 기준 | ≥ 0.08 | ≤ 0.70 | 0.5~1.3 |

- 시뮬(aim_range, 2026-11-27): 정지 표지·사과 판, 빨간 원기둥이 걸러지고 불 판 3개만 남음.
  pan −40~40°(10° 간격) × tilt 0/8/16° = 27자세를 훑었을 때 확인된 목표가 가리킨 물체: pinhole fire_1 24·fire_2 3,
  wideangle fire_1 27 → **헷갈리는 그림·빨간 원기둥·사람으로 가는 오탐 0회**. 자세별 후보 수 최대 3 (= 불 판 3개)
- **실물 미검증**: 실제 카메라·조명·인쇄 색에서는 노랑이 줄거나 흰색으로 날 수 있음 → 실물 사진으로 다시 맞출 것. 그래도 YOLO 학습 전까지 시연 공간의 빨강·주황·노란 물체는 치울 것
- YOLO로 바뀌면 이 거르기는 적용하지 않음
- **그늘**: corridor 월드를 처음 aim_range와 같은 해(−0.4 0.2 −0.9)로 비췄을 때 벽 그늘이 판을 덮어 불 그림 V가 118, 거의 머리 위 조명에서는
  세운 판 앞면이 어두워 V 127 → `fire_model.yaml` HSV 하한 V 150 밑이라 아예 못 잡음. Gazebo 카메라에는 자동 노출이 없어 더 심함.
  시뮬은 조명을 판 앞면 쪽으로 바꿔 해결. **실물 HSV를 맞출 때(08_hsv_tuner) 그늘·역광 사진을 꼭 넣을 것**

## 시험

`python3 -m pytest src/turret_perception/test -q` — 13개 통과: 모델 없으면 HSV, 불 그림 상자 크기·위치, negatives 8개 모두 걸러짐,
빨간 막대 걸러짐, N프레임 확인·멀리 튀면 초기화, 거르기 끄면 정지 표지도 잡힘. 처리 시간: 시뮬 1280×720에서 평균 1.3~1.7 ms (개발 PC)

## 사람 검출 부하 (2026-11-27, 개발 PC 10코어, Gazebo와 같이)

- 처음 같은 콜백에서 2프레임마다 돌렸을 때: 불 검출이 초당 2~6장으로 떨어짐 (ONNX가 모든 코어를 씀)
- 따로 도는 스레드 + 초당 5회: 여전히 불 검출 초당 5~6장
- ONNX 스레드 2개로 제한(turret_tools OnnxYolo의 세션만 바꿔 끼움): 불 검출 초당 19~22장, 사람 검출 평균 50 ms
- **온보드 PC(i5, GPU 없음)에서는 다시 재야 함** (8단계)

## YOLO 경로 (8단계, 2026-11-27)

- `fire.onnx`가 생기면(fire_model.yaml `model_path`) 코드 수정 없이 YOLO로 바뀜. 불 모델은 아직 없어서 **공개 yolo11n(COCO)으로 경로만 확인** (시험 `test_switches_to_onnx_when_model_file_exists`)
- YOLO일 때는 HSV 거르기를 적용하지 않음. ONNX 스레드 수 `onnx_threads`(기본 4)
- CPU 추론 시간 (개발 PC Intel Core Ultra 5 225F 10코어, Gazebo 없이 단독, yolo11n 640, 1280×720 영상):

  | ONNX 스레드 | 1 | 2 | 4 | 8 |
  |---|---|---|---|---|
  | 평균 | 64.2 ms | 35.4 ms | 22.7 ms | 17.5 ms |

  HSV + 거르기: 1.7 ms/프레임. **온보드 PC(i5, GPU 없음)는 실물에서 다시 잴 것** — 불 YOLO와 사람 YOLO를 같이 돌리면 카메라 프레임률을 못 따라갈 수 있음
