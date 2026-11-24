# turret_description — 터렛 URDF (연습용, 추정 치수)

CAD 사진 1번(최신)을 보고, 사진 속 다이나믹셀 MX-106(40.2 × 46.0 × 65.1 mm)을 자로 삼아 만든 연습용 모델.
치수는 ±20% 추정값이다. **CAD(Fusion 어셈블리)가 오거나 첫 대면 때 줄자로 재면 `urdf/turret.xacro` 맨 위 변수만 바꾸면 된다.**

## 실행

```bash
ros2 launch turret_description display.launch.py                  # RViz + 관절 슬라이더
ros2 launch turret_description display.launch.py cam_model:=wideangle
python3 tools/check_turret.py --aim-h 0.20 --write-keepout config/keepout_from_urdf.yaml   # 설계 점검
python3 tools/preview.py --pan 30 --tilt 20 --out p.png                                   # ROS 없이 그림
```

## 약속 (turret_tools와 같음)

| 항목 | 약속 |
|---|---|
| pan (`turret_pan_joint`) | + = 위에서 볼 때 반시계 = 왼쪽으로 돎 |
| tilt (`turret_tilt_joint`) | + = 아래로 숙임 |
| 카메라 광학 프레임 | `turret_camera_optical_frame`: z 앞, x 오른쪽, y 아래 |
| 레이저 | `turret_laser_link`: x = 빔 방향 |

터렛 프레임은 전부 `turret_`로 시작한다. 팀 URDF의 `camera_link`, 라이다 프레임과 겹치지 않게 하려고.

## 좌표계 트리

```
base_footprint → base_link ─┬ left_wheel, right_wheel, caster_*   (본체: 임시, 팀 URDF로 교체)
                            ├ lidar_link, imu_link
                            └ turret_mount → [pan] turret_pan_link → [tilt] turret_tilt_link
                                                 ├ turret_camera_link → turret_camera_optical_frame
                                                 └ turret_laser_link
```

## 파일

| 파일 | 내용 |
|---|---|
| `urdf/robot.urdf.xacro` | 본체 + 터렛 조립. `sim_mode` mock·gazebo·real, `cam_model` pinhole·wideangle |
| `urdf/turret.xacro` | 터렛 (내 담당). 치수 변수, 관절 한계, Gazebo 카메라 |
| `urdf/robot_base_placeholder.xacro` | 본체 임시 모델. 팀 URDF가 오면 통째로 교체 |
| `urdf/turret_ros2_control.xacro` | 관절 2개 ros2_control. real은 팀 인터페이스가 정해지면 결정 |
| `config/controllers.yaml` | 시뮬용 컨트롤러 (위치 / 궤적) |
| `config/keepout_from_urdf.yaml` | 방향별 tilt 상한 (상판·라이다 간섭). turret_tools `turret.yaml`에 들어감 |
| `models/fire_board/` | Gazebo용 불 판. 아래 "불 판" 참고 |
| `rviz/turret.rviz` | RViz 기본 화면 |
| `tools/check_turret.py` | 방향 약속, 높이, 조준 가능 범위, 간섭, 금지 구역, 라이다 가림 점검 |
| `tools/make_fire_texture.py` | 불 그림(`turret_tools/assets/emoji/fire.png`)으로 불 판 텍스처 `fire_board.png` 생성 |
| `check_report.txt` | 위 점검 결과 (현재 추정 치수 기준) |

## 불 판 (`models/fire_board/`)

시연용 불 모형(인쇄한 불 그림을 단색 판에 붙여 세운 것)과 같은 모양.

- 판 0.25 m(가로) × 0.30 m(세로), 판 색 RGB (238, 238, 236), 판 중심 높이 0.20 m (`model.sdf`의 board pose)
- 그림 = `turret_tools/assets/emoji/fire.png` (AI로 생성한 불 그림). 그림에서 투명하지 않은 부분(alpha > 16)의
  높이가 0.15 m가 되게 판 가운데에 붙임. 지금 그림 기준 가로 약 0.126 m
- 텍스처 `materials/textures/fire_board.png`: 500 × 600 px, 1 px = 0.5 mm (그림 252 × 300 px)
- 실제 판을 만들면 크기·중심 높이를 재서 `model.sdf`, turret_tools `fire_model.yaml`의 `fire_model_height_m`,
  `check_turret.py --aim-h`에 반영

> **불 판 텍스처(`fire_board.png`)는 저장소에 없음.** 불 그림이 비공개라서 그걸로 만든 텍스처도 올리지 않는다.
> `turret_tools/assets/emoji/fire.png`를 넣은 뒤 아래로 만들 것 (없으면 Gazebo에서 판에 그림이 안 보임).
>
> ```bash
> python3 tools/make_fire_texture.py      # → models/fire_board/materials/textures/fire_board.png
> ```
>
> 텍스처를 새로 만든 뒤에는 `colcon build`를 다시 해야 install 폴더에 복사된다.

## 이번에 고친 것 (v0.2)

- `package.xml`의 `<n>` 태그를 `<name>`으로 고침 (원래대로면 colcon 빌드가 실패함)
- 프레임 이름 `camera_link`·`laser_link`·라이다 `laser` → `turret_camera_link`·`turret_laser_link`·`lidar_link`
- gazebo 모드에 바퀴 구동(DiffDrive)과 바퀴 관절 상태 발행 추가 (가짜 미션 5 m 왕복용)
- Gazebo 광각 카메라(`cam_model:=wideangle`, 어안 equidistant) 선택 가능
- 점검 스크립트에 금지 구역 계산 추가, 조준점 높이 인자를 `--aim-h`로 (판에 붙인 그림 중심 높이)
- RViz 설정 파일, 설치 경로(models, rviz, tools)

## 점검 결과 요약 (추정 치수 기준, `check_report.txt`)

- 방향 약속은 전부 맞음 (xacro 변환 + 순기구학으로 확인)
- 판 중심 0.20 m일 때 0.5 m 앞은 tilt 약 32°, 0.75 m는 약 22° 필요. 앞쪽 금지 구역 상한이 35°라 0.5 m도 앞쪽은 가능
- 정후방 ±10°는 pan 한계(±170°) 밖. 뒤쪽은 라이다 때문에 tilt 20°까지만 → **터렛 0° 방향과 복귀 때 주로 볼 방향을 하드웨어 담당과 확인**
- 뒤쪽 가까운 불(0.5 m)은 빔이 차체를 지나가서 못 맞힘
- 터렛 기둥이 라이다 스캔 평면을 약 12° 가림 → 내비게이션 담당에게 알림

## 실물 미검증

Gazebo는 이 저장소를 만든 환경에서 실행해보지 못했다. 다음은 처음 띄울 때 꼭 확인:
- 광각 카메라(`wideanglecamera`)가 영상을 내는지, 카메라 정보 토픽 이름
- DiffDrive로 로봇이 움직이는지, odom·tf가 브리지로 넘어오는지
- 불 판 그림이 앞면에 똑바로 보이는지 (회전·뒤집힘)
