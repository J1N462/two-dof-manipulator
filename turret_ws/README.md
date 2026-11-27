# turret_ws — 2차사고 방지 로봇의 터렛 서브시스템 (ROS 2 Jazzy)

로봇이 출발점으로 돌아오면서 터렛 카메라로 뒤쪽을 훑는다. 불 모형(인쇄한 불 그림)을 찾으면 로봇에 정지를 요청한다.
로봇이 멈추면 2축(pan·tilt) 터렛으로 조준하고, 안전 조건을 모두 만족할 때만 레이저를 1초 비춘다(진압 흉내). 그 뒤 재출발을 허용한다.
**지금까지의 결과는 전부 시뮬레이션(Gazebo Harmonic)이다. 실물 미검증.**

## 시스템 그림

```mermaid
flowchart LR
  CAM[터렛 카메라] --> DET[fire_detector<br/>HSV / YOLO, 사람 검출]
  DET -->|confirmed| AIM[aim_solver<br/>거리 추정·시차·역기구학]
  DET -->|persons| SAF
  AIM -->|/turret/aim| MIS[turret_mission<br/>상태머신]
  AIM --> SAF[turret_safety<br/>인터록 10조건]
  NAV[팀 미션·Nav2] <-->|stop_request / engage_fire 액션 / 토픽| MIS
  MIS -->|cmd_angles| DRV[turret_driver<br/>mock · sim · team]
  MIS -->|fire_request| SAF
  SAF -->|laser_request| DRV
  DRV <--> HW[팀 터렛 인터페이스<br/>MX-106 ×2, 레이저]
  TOOLS[(turret_tools config/*.yaml<br/>보정·검출 설정)] -.-> DET & AIM & DRV & SAF
```

## 내 파트 범위

| 한다 | 안 한다 (다른 담당) |
|---|---|
| 불 검출, 조준, 터렛 미션 상태머신, 레이저 인터록, 하드웨어 어댑터, 시뮬 | 모터 직접 제어(팀 터렛 인터페이스로만), Nav2·전체 미션 순서, 본체 URDF |
| 보정·데이터 도구 (`../turret_tools`) | 불 검출 학습 (사진을 찍은 뒤 따로) |

## 패키지

| 패키지 | 내용 | README |
|---|---|---|
| `turret_description` | 터렛 URDF (하드웨어 담당 CAD 기준), 불 판·헷갈리는 그림 모델, 점검 도구 | [링크](src/turret_description/README.md) |
| `turret_interfaces` | 메시지(TurretCommand, TurretStatus, AimSolution, SafetyStatus, MissionState), 액션 EngageFire | — |
| `turret_driver` | 하드웨어 어댑터. 다른 노드는 이것만 봄. 관절 한계·금지 구역 재적용, 명령 끊기면 레이저 OFF | [링크](src/turret_driver/README.md) |
| `turret_perception` | fire_detector: HSV ↔ ONNX 자동 전환, N프레임 확인, 사람 검출 | [링크](src/turret_perception/README.md) |
| `turret_aiming` | aim_solver(one-shot·서보잉 항), 시뮬 레이저 참값, 조준 평가 | [링크](src/turret_aiming/README.md) |
| `turret_mission` | 상태머신, 정지 요청 타이밍, 액션 서버, 시뮬 가짜 미션 | [링크](src/turret_mission/README.md) |
| `turret_safety` | 레이저 인터록 (레이저 요청은 여기서만) | [링크](src/turret_safety/README.md) |
| `turret_bringup` | sim·real launch, 시험 월드, 브리지 | [링크](src/turret_bringup/README.md) |

문서: [INTERFACES](docs/INTERFACES.md) (팀원과 맞출 것) · [SAFETY](docs/SAFETY.md) · [CALIBRATION](docs/CALIBRATION.md) · [DATASET](docs/DATASET.md)

## 실행

```bash
cd ~/dev/capstone/turret_ws
./build.sh && source install/setup.bash                 # 시스템 파이썬 고정 빌드
colcon test --packages-select turret_driver turret_perception turret_aiming turret_mission turret_safety && colcon test-result
python3 -m pytest ../turret_tools/tests -q

ros2 launch turret_bringup sim.launch.py                                   # 확인용 월드
ros2 launch turret_bringup sim.launch.py world:=aim_range                  # 정지 조준 시험장
ros2 launch turret_bringup sim.launch.py world:=corridor mission:=fake fire_enabled:=true   # 미션 (5 m 왕복, 조사까지)
ros2 launch turret_bringup real.launch.py image_topic:=<카메라 토픽>        # 실물 (미검증, armed 기본 false)
```

먼저 넣어야 하는 것 (저장소에 없음): `../turret_tools/assets/emoji/fire.png`(불 그림),
`src/turret_description/tools/make_fire_texture.py`로 불 판 텍스처, CAD 메시(없으면 `use_meshes:=false`).

## 결과 (시뮬, 2026-11-27)

| 시험 | 결과 | 자세히 |
|---|---|---|
| 정지 상태 one-shot 조준 (aim_range, 1.4~2.9 m) | 21/21 성공 (pinhole·wideangle 각각), 판 위 오차 평균 7~20 mm, 안정→조사 준비 0.2 s | turret_aiming README |
| 비주얼 서보잉 | 20/21 성공, 정확도는 one-shot과 같음, 약 5배 느림(1.0~1.4 s), 오버슈트 0.1~0.8° | turret_aiming README, `results/aim_ab.png` |
| 오탐 (27자세 훑기) | 헷갈리는 그림·빨간 원기둥·사람으로 가는 확인 0회 | turret_perception README |
| corridor 미션 (액션·토픽·서보잉) | 불 판 2개 모두 정지·조준, 조준 참값 9~14 mm, 같은 판에 다시 안 멈춤 | turret_mission README |
| 조사까지 | 사람 없음 2/2 조사 (약 1 s, 참값 11~15 mm). 사람이 시야에 있으면 레이저 한 번도 안 켜짐 | docs/SAFETY.md |
| 지연 | 영상 → 조준 해 33~68 ms, 명령 → 도착 0.05~0.11 s, 불 검출 1.3~3 ms/프레임, 사람 검출 약 50 ms | turret_mission·perception README |
| 단위 시험 | colcon test 83개 + turret_tools 26개 통과 | — |

## 한계

- HSV 검출은 색 기반이라 그늘·역광에서 못 잡고(V < 150), 빨강·주황 물체는 색·모양 거르기로 막았지만 실물 미검증 → **YOLO 학습 전까지 시연 공간의 빨강·주황·노란 물체 치우기**
- 조준점이 그림 중심보다 0.3~0.4° 아래 (HSV 상자가 가는 불꽃 끝을 빼먹음) → 실물에서 `aim_point_y_ratio` 맞추기
- 조준 가능 방향은 **로봇 후방 ±44°, 1.5 m 이상**. 옆의 불은 발견만 가능 → 미션 쪽 대응(제자리 회전 등) 필요
- 사람은 카메라 시야 안에서만 볼 수 있음 (시야 밖·가장자리 사람은 못 봄)
- 시뮬의 관절은 이상적(지연·속도만 흉내), 차체 흔들림 거의 없음, 바퀴 odom은 회전 뒤 크게 틀어짐(자세는 참값으로 대신)
- 개발 PC(10코어)에서 잰 처리 시간. 온보드 i5(GPU 없음)는 다시 재야 함

## 실물 미검증 항목

1. 팀 터렛 인터페이스 (토픽·형식·단위·부호·영점·피드백·하트비트·워치독) — team backend는 가정값 틀
2. 레이저 모듈 위치·출력·등급, 아밍 스위치·비상정지 배선 (docs/SAFETY.md 하드웨어 쪽 요구)
3. 카메라: 어안 보정(02), 해상도·프레임률, 영상 토픽, 자동 노출에서 HSV
4. 터렛 보정(09)·레이저 보정(10), 실제 조준 오차 (11_aim_check A·B)
5. 터렛 장착 위치(mount_x·y), 본체 URDF(상판·라이다 간섭, 카메라에 보이는 자기 몸체)
6. 정지 요청 지연·감속도, 정지 후 흔들림과 안정 대기 시간
7. 사람 검출(yolo11n) 실제 성능, 온보드 PC 처리 시간
8. 불 검출 YOLO 학습·평가 (사진 촬영 뒤)
9. RViz·Gazebo 화면 일부는 사용자 확인 (2단계), 나머지는 자동 점검 (영상 저장·참값)
