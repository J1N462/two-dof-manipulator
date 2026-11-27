# turret_aiming — 조준

| 노드 | 하는 일 |
|---|---|
| `aim_solver` | 확인된 불(`/turret/fire/confirmed`) → 레이저가 그 점을 지나는 (pan, tilt) → `/turret/aim` (`AimSolution`) |
| `laser_truth` | (시뮬 전용) 레이저 광선과 판의 교차점 = 참값 → `/turret/sim/laser_truth` (JSON), RViz 마커 `/turret/sim/laser_marker` |
| `aim_eval` | (시뮬) 정지 상태 조준 평가 → `turret_ws/results/aim_<tag>.csv` |

## 계산 순서

1. 상자 → 조준 화소: 가로 가운데, 위에서 `aim_point_y_ratio`(fire_model.yaml, 0.5)
2. 화소 → 광선: turret_tools `common.undistort_normalized` (어안이면 cv2.fisheye) — turret_tools와 같은 결과 (시험으로 확인)
3. 거리 추정 두 가지 (`distance_method`)
   - `plane`: 판 중심 높이(`aim_height_m` 0.20, 가정값)를 지나는 수평면과 광선 교차 (카메라 자세는 robot_description 순기구학 + 영상 시각의 관절 각)
   - `box`: 그림 높이(`fire_model_height_m` 0.15)와 상자 높이, 왜곡을 편 좌표 (`common.distance_from_box`)
4. 목표점(base_footprint) → 레이저 광선이 지나는 (pan, tilt) 역기구학. 레이저 프레임에서 직접 풀어서 **카메라-레이저 시차가 저절로 들어감**
5. 명령 한계(turret.yaml) 밖이면 `valid=false`

`kinematics.py`는 robot_description을 직접 읽는다 (urdf_parser_py 없음).
★ scipy `least_squares`는 시작값이 1e-19 같은 아주 작은 값이면 한 걸음도 못 간다 (시뮬 피드백에서 실제로 생김) → 작은 값은 0으로 다듬고, 실패하면 0에서 다시 품.

## 시뮬 결과 (2026-11-27, aim_range, one-shot 20회씩, 시뮬 전용·실물 미검증)

무작위 시작 자세(pan ±35°, tilt −5~12°) → 안정 0.3 s → 새 영상의 해 한 번 → 이동 → 도착(피드백) → 0.3 s 뒤 참값.
성공 = 불 판에 맞고 판 중심에서 30 mm 이내. CSV: `turret_ws/results/aim_oneshot_*.csv`

| 카메라 / 거리 추정 | 성공 | 판 위 오차 평균 / 최대 | 가로 평균 | 세로 평균 | 거리 오차 (평면 / 상자) | 영상→해 | 이동 |
|---|---|---|---|---|---|---|---|
| pinhole / plane | 20/20 | 7.3 / 8.9 mm | −1.1 mm | −7.1 mm | −25 / +92 mm | 11 ms | 0.29 s |
| pinhole / box | 20/20 | 5.5 / 8.1 mm | +0.6 mm | +4.0 mm | −24 / +93 mm | 12 ms | 0.30 s |
| wideangle / plane | 20/20 | 7.2 / 9.5 mm | −1.1 mm | −6.9 mm | −23 / +81 mm | 15 ms | 0.28 s |

- 목표는 거의 항상 가장 가까운 판(fire_1, 1.5 m)이 골라짐 (가장 큰 HSV 덩어리). 다른 거리는 5단계 이후에 따로 시험
- 상자 거리는 6~7 % 길게 나옴: 렌더링된 HSV 상자가 그림 실제 높이보다 조금 작음. 조준 오차에는 영향이 작음 (시차 15 cm라서)
- 세로 −7 mm(plane): 조준 화소(상자 가운데)와 그림 중심의 차이로 보임
- wideangle은 gz camera_info 대신 `turret_bringup/config/sim_wideangle_camera_info.yaml`(equidistant, f = 666.7 px 계산값)을 씀. 오차가 pinhole과 같아 계산값이 맞는 것으로 봄

## A(one-shot)·B(비주얼 서보잉) 비교 (2026-11-27, 시뮬 전용·실물 미검증)

- B: 새 영상마다 `다음 명령 = 영상 시각 관절 각 + gain × (목표 화소 − 레이저 기준 화소)의 각도 차`, 한 번에 `max_step_deg`까지.
  차이가 `tol_deg` 안에 `hold_frames` 프레임 연속이면 조사 준비 끝. 값은 turret_tools `turret.yaml servo:` 그대로 (gain 0.6, 5°, 0.3°, 5프레임)
- 레이저 기준 화소: `laser_ref_source: urdf`(시뮬, URDF 레이저 위치로 계산 = 10번 보정의 u = u_inf + a/d 모델) | laser_calib.yaml 경로(실물)
- 목표 선택 `target_select: center`(화면 가운데에 가장 가까운 후보)로 바꿔 판 3개를 고르게 시험 (판마다 7회, 시작 = 판 방향 ±10°)
- 그래프 `turret_ws/results/aim_ab.png` (`results/plot_ab.py`), CSV `results/aim_ab_*.csv`

| 방식 · 카메라 | 성공 | fire_1 (1.37 m) | fire_2 (2.06 m) | fire_3 (2.86 m) | 안정→조사 준비 | 오버슈트 평균 |
|---|---|---|---|---|---|---|
| A one-shot · pinhole | 21/21 | 8.4 mm | 13.7 mm | 20.1 mm | 0.20~0.22 s | 0.02~0.05° |
| B 서보잉 · pinhole | 20/21 | 8.3 mm | 16.7 mm | 20.5 mm (최대 31.0) | 1.01~1.35 s | 0.35~0.80° |
| A one-shot · wideangle | 21/21 | 7.2 mm | 11.2 mm | 14.3 mm | 0.20~0.23 s | 0.01~0.04° |
| B 서보잉 · wideangle | 20/21 | 7.1 mm | 10.2 mm | 14.3 mm (최대 33.5) | 0.95~1.44 s | 0.12~0.78° |

(판 위 오차 = 판 중심에서 레이저가 맞은 점까지 평균. 성공 = 불 판 안·30 mm 이내)

읽은 것
- **오차의 대부분은 세로 방향이고 각도로 약 0.3~0.4°로 일정** (pinhole 세로 −8 / −14 / −20 mm). 방식(A·B)과 상관없음
  → 조준 화소(HSV 상자 가운데)가 그림 중심보다 조금 아래. 멀수록 불꽃 끝의 가는 부분이 HSV 범위에서 빠져 상자 위쪽이 내려옴
  (상자 높이 거리 추정이 멀수록 더 길게 나오는 것과 같은 원인: +115 / +242 / +498 mm). 보정은 실물 사진(또는 YOLO 상자)으로 `aim_point_y_ratio`를 맞출 일
- **시뮬에서는 A가 B보다 빠르고(약 5배) 정확도는 같음.** 시뮬은 기구학 모델이 정확하고 모터 오차·백래시가 없어서 한 번 계산이 그대로 맞음.
  B의 장점(기구학·보정 오차를 화면에서 되먹임으로 없앰)은 실물에서 터렛 보정 오차·백래시가 있을 때 나타날 것 → **실물 비교 필요**
- B는 오버슈트가 있음 (gain 0.6에 카메라 지연·관절 이동이 겹침). B 실패 2회는 모두 fire_3(2.9 m)에서 31·34 mm
- wideangle이 pinhole보다 오차가 작음: 같은 1280 px에 화각이 비슷하지만 계산한 equidistant 모델이 가운데 부근에서 화소당 각도가 작음 (f 666.7 vs 448.1 px)

## 시험

`python3 -m pytest src/turret_aiming/test -q` — 12개 통과. 가짜 장면은 scipy Rotation + cv2 투영으로 따로 만듦:
순기구학 일치, 화소↔광선(pinhole·어안)이 turret_tools와 같음, 평면 교차로 점 복원, 상자 높이로 깊이 복원(어안 포함, 3 %),
역기구학 결과를 독립 계산으로 확인, 작은 시작값 회귀, 시차(레이저가 위면 더 숙임), 조준 화소, 참값 기하
