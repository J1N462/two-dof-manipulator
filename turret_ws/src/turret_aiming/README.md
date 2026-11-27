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

## 시험

`python3 -m pytest src/turret_aiming/test -q` — 12개 통과. 가짜 장면은 scipy Rotation + cv2 투영으로 따로 만듦:
순기구학 일치, 화소↔광선(pinhole·어안)이 turret_tools와 같음, 평면 교차로 점 복원, 상자 높이로 깊이 복원(어안 포함, 3 %),
역기구학 결과를 독립 계산으로 확인, 작은 시작값 회귀, 시차(레이저가 위면 더 숙임), 조준 화소, 참값 기하
