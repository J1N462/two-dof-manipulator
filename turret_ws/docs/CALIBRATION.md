# 보정 (CALIBRATION) — turret_tools 절차 요약과 ROS 연결

보정은 **turret_tools**로 한다 (ROS 없이, 카메라·터렛만 있으면). 결과 yaml을 ROS 노드가 그대로 읽는다.
자세한 사용법은 [turret_tools README](../../turret_tools/README.md).

## 순서 (처음 한 번, 카메라·레이저를 다시 붙이면 다시)

| 순서 | 도구 | 재는 것 | 결과 | ROS에서 읽는 곳 |
|---|---|---|---|---|
| 1 | `01_make_checkerboard.py` | — (인쇄) | `checkerboard.png` | — |
| 2 | `02_calib_camera.py --fisheye` | 카메라 내부 파라미터 (어안) | `config/camera_intrinsics.yaml`, `config/camera_info.yaml` (equidistant) | `aim_solver camera_info_source: turret_tools` |
| 3 | `09_calib_turret.py` | 명령 각 ↔ 실제 각 (배율·영점·백래시) | `config/turret_calib.yaml` | `turret_driver.calib.TurretCalib` (team backend, 10단계) |
| 4 | `10_calib_laser.py` | 카메라 ↔ 레이저 기준점 u = u_inf + a/d, v = v_inf + b/d (왜곡을 편 화소) | `config/laser_calib.yaml` | `aim_solver laser_ref_source: turret_tools` |
| 5 | `11_aim_check.py` | 현장 조준 오차 (A·B) | `results/aim_log_<장소>.csv` | — |

- 어안 보정은 **OpenCV 4.x**에서 (5.0은 수렴 불안정). 시스템 OpenCV 4.6.0에서 turret_tools 시험 통과
- 카메라를 바꾸면 2 → 4, 레이저를 다시 붙이면 4 (+3)
- `laser_calib.yaml`의 `camera_model`이 지금 카메라 모델과 다르면 aim_solver가 시작하지 않음 (10 다시)

## ROS 쪽 설정 (실물)

```yaml
# turret_aiming/config/aiming.yaml
camera_info_source: turret_tools   # config/camera_info.yaml (없으면 camera_intrinsics.yaml)
laser_ref_source: turret_tools     # config/laser_calib.yaml
```

시뮬은 `camera_info_source: topic`(pinhole) 또는 `turret_bringup/config/sim_wideangle_camera_info.yaml`, `laser_ref_source: urdf`.

## 연결 확인 (2026-11-27, 시뮬·가짜 파일, 실물 미검증)

- 02가 쓰는 두 파일(camera_info.yaml·camera_intrinsics.yaml)을 같은 값으로 만들어 → 화소 → 광선이 서로 같고 turret_tools `pixel_to_angles`와 같음 (pinhole·어안)
- 10의 `fit_parallax`에 URDF 레이저 위치로 만든 가짜 측정을 넣어 → 맞춘 모델이 URDF 계산과 1e-6 px까지 같음
- 09 형식 `turret_calib.yaml` → `TurretCalib`가 turret_tools `Turret.actual_to_cmd/cmd_to_actual`와 같음 (무작위 100개). 파일이 없으면 보정 없음
  (시험: `src/turret_aiming/test/test_calib_files.py`)
- 시뮬용 `laser_calib.yaml`(10 형식, `turret_bringup/tools/make_sim_laser_calib.py`)로 서보잉 21회 × 2카메라: 21/21, 판 위 오차 평균 13 mm
  (URDF 계산으로 한 5단계 결과 10.5~15.2 mm와 같은 수준). 카메라와 레이저가 둘 다 숙여지는 링크에 있어 터렛 0°에서 잰 값이 다른 자세에서도 맞음

## 실물에서 할 일

1. 02로 어안 보정 → `fov_deg`와 재투영 오차(0.5 px 이하가 좋음) 확인
2. 09로 터렛 보정 → 배율이 1에서 5 % 넘게 벗어나거나 백래시 1° 초과면 하드웨어 담당과 확인
3. 레이저 모듈 위치가 정해지면 `turret.xacro` `laser_xyz`를 고치고 10으로 기준점 재기
4. 11로 A·B 비교 (시뮬 결과는 `turret_aiming` README)
