# turret_bringup — 실행 파일 모음

지금은 Gazebo 시뮬(`sim.launch.py`)과 확인용 월드(`turret_check.sdf`)만 있다. 실물용 launch는 팀 터렛 인터페이스가 정해진 뒤 추가.

## 빌드

```bash
cd ~/dev/capstone/turret_ws
./build.sh          # source /opt/ros/jazzy/setup.bash + colcon build (시스템 파이썬 고정)
source install/setup.bash
```

`./build.sh`를 쓰는 이유: PATH에 `~/.local/bin/python3.10`(uv)이 먼저 있으면 CMake가 그 파이썬을 잡아 빌드가 실패한다.

## 시뮬

월드: `turret_check`(확인용, 불 판 2개), `aim_range`(정지 조준 시험장: 불 판 3·헷갈리는 그림 2·빨간 원기둥·사람 모형, 칸막이 벽 2개),
`corridor`(미션 시험: 복도, 불 판 2·정지 표지·빨간 원기둥, 사람은 출발점 뒤). `aim_range`·`corridor`는 `tools/make_worlds.py`가 만듦 (판 위치를 한 곳에서).

미션: `ros2 launch turret_bringup sim.launch.py world:=corridor mission:=fake [nav_mode:=action|topic|both] [aim_method:=oneshot|servo] [fire_enabled:=true] [results_tag:=이름]`
소환 자세 `spawn_x/spawn_y/spawn_yaw` (world → odom 고정 변환도 같이). 시뮬 자세 참값 `/ground_truth/odom` (gz OdometryPublisher)
`aim_range`의 판 위치는 `config/aim_range_targets.yaml`(참값 계산용)과 같은 값. 사람 모형은 Gazebo Fuel에서 처음 실행 때 받아 `~/.gz/fuel`에 저장됨.

| 인자 | 기본 | 내용 |
|---|---|---|
| `world` | turret_check | `worlds/<이름>.sdf` |
| `cam_model` | pinhole | pinhole \| wideangle (wideangle이면 aim_solver가 `config/sim_wideangle_camera_info.yaml` 사용) |
| `driver` | true | turret_driver (backend sim) |
| `stack` | true | fire_detector + aim_solver + laser_truth(`config/<world>_targets.yaml`이 있을 때) |
| `distance_method` | plane | aim_solver 거리 추정 plane \| box |

조준 평가: `ros2 run turret_aiming aim_eval --ros-args -p use_sim_time:=true -p trials:=20 -p tag:=oneshot -p targets_file:=$(ros2 pkg prefix turret_bringup)/share/turret_bringup/config/aim_range_targets.yaml`

```bash
ros2 launch turret_bringup sim.launch.py                       # Gazebo 창 + RViz (기본: pinhole 카메라, CAD 메시)
ros2 launch turret_bringup sim.launch.py cam_model:=wideangle  # 어안(equidistant) 카메라
ros2 launch turret_bringup sim.launch.py use_meshes:=false     # CAD 메시가 없을 때 (단순 모양)
ros2 launch turret_bringup sim.launch.py headless:=true rviz:=false   # 화면 없이 (자동 점검)
```

| 토픽 | 내용 |
|---|---|
| `/turret/image_raw`, `/turret/camera_info` | 터렛 카메라. ★ wideangle의 camera_info는 틀림 (turret_description README "가정·미검증") |
| `/joint_states` | 터렛 관절(joint_state_broadcaster) + 바퀴(gz). 바퀴 관절 상태가 gz 물리 스텝마다 와서 약 1.1 kHz |
| `/turret/cmd_angles` → `/turret/joint_states`, `/turret/status` | **터렛은 이걸로 움직임** (turret_driver, backend sim. `driver:=false`면 안 띄움) |
| `/turret_position_controller/commands` | 위치 컨트롤러 `[pan, tilt]` rad (드라이버가 보냄. 드라이버를 띄웠으면 직접 보내지 말 것) |
| `/turret_trajectory_controller/joint_trajectory` | 궤적 컨트롤러 (비활성으로 올림. 위치 컨트롤러와 동시에 못 씀) |
| `/cmd_vel` → `/odom`, `/tf` | 본체 바퀴 구동 (DiffDrive), `odom → base_footprint` |

손으로 움직여 보기 (드라이버가 명령이 끊기면 레이저만 끄고 자세는 유지하므로 `--once`로도 움직임):

```bash
ros2 topic pub --once /turret/cmd_angles turret_interfaces/msg/TurretCommand "{pan: 0.0, tilt: 0.1853}"   # 카메라 가운데에 정후방 판 (tilt 10.62°)
ros2 topic pub --once /turret/cmd_angles turret_interfaces/msg/TurretCommand "{pan: 0.0, tilt: 0.2775}"   # 레이저가 정후방 판 중심을 겨눔 (tilt 15.9°)
ros2 topic pub --times 30 -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
```

레이저(발사점)가 카메라보다 약 15 cm 위에 있어서, 레이저가 판을 겨누는 각도(15.9°)에서는 카메라 화면에서 판이 가운데보다
약 46 px 위에 보인다 (계산 (640, 314) px, 시뮬 영상 실측 (635~639, 310~314) px, 2026-11-27).

## 파일

| 파일 | 내용 |
|---|---|
| `launch/sim.launch.py` | Gazebo + 로봇 소환 + ros2_control 컨트롤러 + 브리지 + turret_driver(sim) + RViz |
| `config/gz_bridge.yaml` | ros_gz_bridge 토픽 목록 |
| `worlds/turret_check.sdf` | 확인용 최소 월드: 바닥 + 불 판 2개 (정후방 1.5 m, 160° 방향 2.0 m). 전체 시험 월드는 4단계 |
| `rviz/sim.rviz` | 로봇 모델, TF, 터렛 카메라 영상 |

불 판에 그림이 안 보이면 텍스처가 없는 것: `turret_description/tools/make_fire_texture.py` (turret_description README "불 판").
