# turret_tools — 터렛 현장 도구 모음

불 모형 검출 학습, 카메라·터렛·레이저 보정, 현장 조준 점검을 **ROS 없이** 바로 할 수 있는 도구들이다.
카메라만 꽂으면 집에서도 돌아가고, 결과는 `config/*.yaml`에 저장돼 ROS 노드가 그대로 읽을 수 있다.

```
pip install -r requirements.txt          # 로봇/노트북
pip install ultralytics                  # 학습하는 컴퓨터(노트북 GPU, Colab)에서만
python -m pytest tests -q                # 도구 자체 점검 (카메라·하드웨어 없이)
```

> **먼저: `assets/emoji/fire.png`(불 그림)를 넣고 실행.** 이 그림(AI로 생성한 불 그림)은 저장소에 없다.
> 12(인쇄 PDF)·13(합성 데이터)이 이 파일을 기본으로 쓴다. 없으면 두 도구는 실행되지 않는다
> (자동 시험만 Noto 그림 `fire_noto.png`로 대신 돈다). 자세한 내용은 `assets/emoji/NOTICE.md`.

## v0.2에서 바뀐 것 (먼저 읽기)

- **각도 부호를 URDF·ROS와 하나로 통일**: pan 왼쪽(반시계)+, tilt 아래+. 예전 "pan 오른쪽+"는 없어짐 (변환 실수 방지)
- **어안 렌즈 지원**: `02_calib_camera.py --fisheye`. 픽셀→각도, 거리 추정, 레이저 보정, 조준 점검이 자동으로 어안 모델을 씀
  - 어안 보정은 **OpenCV 4.x**에서 (5.0의 `cv2.fisheye.calibrate`는 수렴이 불안정해서 requirements를 4.x로 고정)
- **하드웨어 연결 분리**: `turret_backend.py` — dryrun / serial / **ros2(팀 터렛 인터페이스)**. 명세가 오면 `turret.yaml`의 `ros2:`만 고치면 됨
  - 하드웨어가 실제 각도를 돌려주면 '도착'을 피드백으로 판정
- **금지 구역(keepout)**: 방향별 tilt 상한. 원통이 상판·라이다에 닿지 않게 (다이나믹셀 보호). URDF 점검 스크립트가 계산
- **불 모형 = 인쇄한 불 그림** (`assets/emoji/fire.png`, AI 생성, 저장소에 없음): `12_make_fire_target.py`(정확한 크기로 인쇄할 PDF), `13_synth_dataset.py`(라벨 없이 합성 학습 데이터)
- 05에 `--synth`: 합성 데이터는 학습(train)에만 섞고, 시험은 언제나 진짜 사진

## 언제 무엇을 다시 하나

| 무엇이 바뀌었나 | 다시 할 것 | 걸리는 시간 |
|---|---|---|
| **장소가 바뀜** (시연장, 실험실) | 아래 "장소가 바뀌었을 때" | 1~2시간 (학습 시간 별도) |
| 조명이 크게 바뀜 (낮↔밤, 창가) | 03으로 그 조명 사진 추가 → 07 평가 → 필요하면 04~06 | 30분~ |
| 카메라 교체, 해상도·초점 변경 | 02 → 10 | 1~2시간 |
| 카메라나 레이저를 떼었다 다시 붙임 | 10 (+ 09) | 1~2시간 |
| 터렛 재조립, 서보 교체, 기어 조정 | 09 | 30분~1시간 |
| 불 모형을 새로 만듦 | 03~07 전부 + `fire_model_height_m` 다시 재기 | 반나절~ |

## 장소가 바뀌었을 때 (체크리스트)

카메라·터렛·레이저 보정(02, 09, 10)은 장소와 상관없어서 **다시 안 해도 된다.** 불 검출만 새 장소에 맞추면 된다.

1. `config/site.yaml`의 `site_name`을 새 장소 이름으로 (예: `demo_hall`)
2. **먼저 지금 모델이 새 장소에서 얼마나 되는지 확인**
   `python 03_capture_dataset.py` → `p`(미리보기)를 켜고 불 모형과 헷갈리는 물건을 비춰봄.
   놓치는 장면, 엉뚱한 걸 잡는 장면이 있으면 그 장면을 골라 찍는다.
3. 촬영 (15~30분): 불 모형을 실제 시연 위치·거리에서 100~200장(`f` 모드), 불 없이 그 장소의 빨간·주황 물건·조명 50장 이상(`n` 모드)
4. 라벨링: `python 04_label_tool.py dataset/raw/demo_hall` — 예전 모델이 상자를 제안하니 맞으면 `a`, 틀린 것만 고친다
5. 데이터셋: `python 05_build_dataset.py --name demo_hall_adapt --eval-site demo_hall`
   (예전 장소 사진은 전부 학습에 쓰고, 시험은 새 장소 사진으로만 → "새 장소에서 되나"를 정직하게 잰다)
6. 이어서 학습: `python 06_train_yolo.py --data dataset/yolo/demo_hall_adapt/data.yaml --base models/<예전모델>/best.pt --name fire_demo_hall`
7. 평가·임계값: `python 07_eval_detector.py --data dataset/yolo/demo_hall_adapt/data.yaml --model models/fire_demo_hall/fire.onnx --set-threshold`
   "불 없는 사진 오탐 0장"이 안 나오면 3번(불 없는 사진)으로 돌아가기
8. 현장 확인: `python 11_aim_check.py` 로 실제 위치에서 조준·측정

학습할 GPU가 없을 때: 2번에서 문제가 작으면 `08_hsv_tuner.py`로 색 범위만 맞춰서 임시로 쓸 수 있다 (오탐이 많아질 수 있어 07로 꼭 확인).

## 처음 한 번 하는 순서

| 순서 | 도구 | 하는 일 | 필요한 것 | 결과 |
|---|---|---|---|---|
| 0 | `12_make_fire_target.py` | 불 모형 인쇄 PDF (그림 높이 정확히) | 프린터, 단색 판 | `prints/fire_target_150mm.pdf` |
| 1 | `01_make_checkerboard.py` | 체커보드 인쇄 파일 | 프린터 | `checkerboard.png` |
| 2 | `02_calib_camera.py --fisheye` | 카메라 자체 보정 (어안) | 체커보드(판에 붙임) | `config/camera_intrinsics.yaml`, `camera_info.yaml` |
| 2-1 | `13_synth_dataset.py` | 합성 학습 데이터 (라벨 자동) | 배경 사진 (03의 n 모드) | `dataset/synth/<이름>/` |
| 3 | `08_hsv_tuner.py` | 임시 색 검출 범위 | 불 모형 | `config/fire_model.yaml`의 hsv |
| 4 | `03_capture_dataset.py` | 학습 사진 촬영 | 불 모형, 헷갈리는 빨간 물건 | `dataset/raw/<장소>/<세션>/` |
| 5 | `04_label_tool.py` | 상자 라벨링 | — | 각 세션 `labels/` |
| 6 | `05_build_dataset.py` | 학습 형식으로 정리 | — | `dataset/yolo/<이름>/data.yaml` |
| 7 | `06_train_yolo.py` | YOLO 학습 + ONNX 변환 | GPU 또는 Colab | `models/<이름>/fire.onnx` |
| 8 | `07_eval_detector.py` | 평가 + 안전한 임계값 | — | `results/eval_*/report.md` |
| 9 | `09_calib_turret.py` | 터렛 영점·배율·유격 | 조립된 터렛, ArUco 마커 | `config/turret_calib.yaml` |
| 10 | `10_calib_laser.py` | 카메라↔레이저 기준점 | 레이저, 흰 판, 줄자 | `config/laser_calib.yaml` |
| 11 | `11_aim_check.py` | 현장 조준·두 방식 비교 | 위 전부 | `results/aim_log_<장소>.csv` |

0~8은 터렛 없이 카메라와 불 모형만 있으면 된다. 추천 흐름: 0 → 2 → 03(n 모드로 배경만 찍기) → 13 합성 → 05 `--synth` → 06 학습 →
03·04로 진짜 사진 100~200장 → 05 → 06(이어서 학습) → 07 평가.

## 도구별 핵심

- **02 카메라 보정**: 판을 화면 곳곳·여러 기울기로 비추면 자동으로 다양한 장면을 모은다. 재투영 오차 0.5 px 이하면 좋음. 찍은 사진은 `calib_images/`에 남아서 `--images`로 다시 계산할 수 있다.
- **03 촬영**: 화면에 지금 검출기 결과가 보인다. 불 없는 장면(`n`)에서 상자가 뜨면 그게 가장 가치 있는 사진이다.
- **04 라벨링**: 노란 상자(?)는 제안, 초록은 확정. 불 없는 사진은 상자 없이 저장(`x`)하면 '음성 샘플'이 된다.
- **05 데이터셋**: 사진이 아니라 촬영 세션 단위로 나눠서, 비슷한 사진이 학습과 시험에 섞이지 않게 한다.
- **07 평가**: 레이저를 쏘는 시스템이라 "불 없는 사진에서 한 번도 안 잡는" 임계값을 우선 추천한다. 틀린 사진은 `results/eval_*/errors/`에 그림으로 저장.
- **09 터렛 보정**: 명령 각도와 실제 각도의 관계(`실제 = 배율 × 명령 + 영점`)와 백래시를 카메라로 잰다. 내려가며 잴 때는 한 칸 넘어갔다 돌아와서, 모든 측정이 같은 방향에서 접근하게 한다.
- **10 레이저 보정**: 카메라와 레이저 사이 간격 때문에 거리마다 레이저 점 위치가 달라진다(`u = u_inf + a/d`). 계산된 간격(mm)이 자로 잰 값과 비슷하면 정상.
- **11 조준 점검**: `o`(한 번 계산해서 쏘기)와 `v`(비주얼 서보잉)로 조준하고, `m`으로 실제 레이저 점을 찍어 오차(mm)를 CSV에 기록한다. 같은 조건에서 번갈아 측정하면 두 방식 비교 표가 된다.

## 좌표·부호 약속 (URDF `turret_description`과 같음)

- 화면 픽셀: u 오른쪽 +, v 아래 +
- 각도: **pan 왼쪽(반시계) +, tilt 아래 +** → 화면 왼쪽의 목표는 pan +, 화면 아래의 목표는 tilt +
- 팀 인터페이스의 부호·단위·영점이 다르면 `turret.yaml`의 `ros2.sign / unit / zero_deg`가 처리. 남은 배율·영점 오차는 `turret_calib.yaml`(09)
- 레이저 보정(`laser_calib.yaml`)의 u, v는 **왜곡을 편 픽셀** 기준 (`space: undistorted_px`)
- 거리 d: 카메라 렌즈에서 목표까지 광축 방향 거리 [m]

## 레이저 안전

- 가시광 **Class 2(1 mW 미만) 이하** 레이저만 사용
- 레이저는 `Turret.laser_pulse()`로만 켜진다: 1회 최대 시간(`max_on_s`), 수평보다 위를 보면 금지, 화면에 사람이 보이면 금지, 프로그램이 죽어도 끄는 처리
- `11_aim_check.py`는 불이 연속으로 확인되고 조준 오차가 작을 때만 발사한다. 사람 검출 모델이 없으면 기본적으로 막힌다
- MCU 펌웨어에도 **"PC 하트비트가 끊기면 레이저 OFF"(워치독)**를 꼭 넣을 것. 도구들은 매 루프 `heartbeat_cmd`를 보낸다
- 보정·시험 중에는 레이저가 향하는 방향에 사람이 없게, 목표판은 카메라 높이 이하에

## 하드웨어 연결 (`turret_backend.py`)

| backend | 언제 | 맞출 것 |
|---|---|---|
| `dryrun` | 하드웨어 없이 흐름 시험 | — |
| `ros2` | **팀 터렛 인터페이스 (기본 예정)** | `turret.yaml`의 `ros2:` 토픽, 메시지 형식, 단위(rad/deg), 부호, 영점, 관절 이름 |
| `serial` | 팀이 MCU 시리얼을 직접 열어줄 때 | `serial:` 명령 문자열 |

- `ros2` 값은 지금 **가정값**이다(명령 `/turret/joint_command` JointState, 상태 `/joint_states`, 레이저 `/turret/laser` Bool, 하트비트 `/turret/heartbeat` Empty). 명세가 오면 고친다
- 지원 명령 형식: `sensor_msgs/JointState`, `std_msgs/Float64MultiArray`, `trajectory_msgs/JointTrajectory`. 다른 형식이면 `Ros2Backend.move()`에 추가
- ROS를 source한 셸에서 실행 (rclpy 필요). **하드웨어 규칙: 분해·배선 변경 없이 명령만**. 처음엔 작은 각도로 방향부터 확인
- `keepout`은 URDF 추정 치수로 계산한 값이다. CAD·실측으로 URDF를 고치면 `check_turret.py --write-keepout`으로 다시 계산해서 붙여 넣기

## ROS 노드와 연결

ROS 패키지(Claude Code로 만드는 `turret_ws`)는 아래 파일을 그대로 읽으면 된다.

| 파일 | 내용 | ROS에서 |
|---|---|---|
| `config/camera_info.yaml` | 카메라 내부 파라미터 (ROS 형식) | camera_info_manager에 바로 사용 |
| `config/camera_intrinsics.yaml` | 같은 값 (OpenCV 형식) | aim_solver |
| `config/turret_calib.yaml` | 터렛 배율·영점·백래시 | 관절 명령 변환 |
| `config/laser_calib.yaml` | 거리별 레이저 기준점 | aim_solver, 비주얼 서보잉 |
| `config/fire_model.yaml` + `models/*/fire.onnx` | 검출 모델·임계값·HSV 대체값 | fire_detector 노드 |

## 검증 상태

| 항목 | 확인 방법 | 상태 |
|---|---|---|
| 픽셀↔각도, 거리 추정, 조준 오차 부호 | 자동 시험 + 가짜 장면 | 확인 |
| 카메라 보정 계산 | 정답을 아는 합성 체커보드 22장 → fx·fy·cx·cy 0.1% 이내 복원 | 확인 |
| 터렛 보정 계산 | 가짜 터렛(배율 0.97, 영점 2°, 백래시 0.8°) → 그대로 복원 | 확인 |
| 레이저 보정 계산 | 가짜 측정(간격 35·20 mm) → 35.1·20.0 mm 복원 | 확인 |
| 레이저 안전 규칙 | 자동 시험 (각도·사람·시간 제한) | 확인 |
| 데이터셋 나누기·평가·오탐 경고 | 합성 데이터로 전체 흐름 | 확인 |
| ONNX 추론 경로 | 공개 yolo11n.onnx로 실행 | 확인 |
| 어안 모델 픽셀↔각도·왜곡 편 좌표 왕복 | 자동 시험 | 확인 |
| 어안 카메라 보정 | 정답을 아는 어안 카메라로 합성한 체커보드 → K 1% 이내, 덮은 범위의 각도 0.3° 이내 (OpenCV 4.14) | 확인 |
| 어안 화면 가장자리 거리 추정 | 자동 시험 (가운데·옆 1.2 m 모두 3 cm 이내) | 확인 |
| 팀 인터페이스 값 변환(단위·부호·영점) | 자동 시험 | 확인 |
| 금지 구역 적용 | 자동 시험 | 확인 |
| 불 모형 인쇄 PDF | A4 페이지·그림 높이 150 mm 확인 | 확인 |
| 합성 데이터 라벨 | 핀홀·어안 둘 다 상자가 붙인 그림과 일치 (자동 시험 + 눈으로 확인) | 확인 |
| 전체 자동 시험 | OpenCV 4.14: 25 통과·1 건너뜀(모델 파일 없음) / OpenCV 5.0: 24 통과·2 건너뜀(어안 보정 포함) | 확인 |
| **ros2 backend** | rclpy 없는 환경이라 실행 못 함. 팀 명세도 아직 없음 | **명세 받고 실물에서 확인 필요** |
| **합성 데이터로 학습한 모델의 실제 성능** | 학습 안 해봄 | **07로 진짜 사진 평가 필요** |
| **06 학습 스크립트** | ultralytics를 설치할 수 없는 환경이라 실행 못 함 | **첫 실행 때 확인 필요** |
| **화면 도구(02·03·04·08·10·11)를 실제 카메라로** | 시작·설정 로딩까지만 확인 | **실물에서 확인 필요** |
| **실물 터렛·레이저** | 하드웨어 없음 | **실물에서 확인 필요** |

## 출처

- 불 그림(`fire.png`): AI로 생성한 그림. 저장소에 포함하지 않음
- 예전 불 그림(`fire_noto.png`, 참고용)과 헷갈리는 그림(`negatives/`): Noto Emoji (Google). 자세한 라이선스는 `assets/emoji/NOTICE.md`
