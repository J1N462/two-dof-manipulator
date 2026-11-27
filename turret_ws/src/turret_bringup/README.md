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

```bash
ros2 launch turret_bringup sim.launch.py                       # Gazebo 창 + RViz (기본: pinhole 카메라, CAD 메시)
ros2 launch turret_bringup sim.launch.py cam_model:=wideangle  # 어안(equidistant) 카메라
ros2 launch turret_bringup sim.launch.py use_meshes:=false     # CAD 메시가 없을 때 (단순 모양)
ros2 launch turret_bringup sim.launch.py headless:=true rviz:=false   # 화면 없이 (자동 점검)
```

| 토픽 | 내용 |
|---|---|
| `/turret/image_raw`, `/turret/camera_info` | 터렛 카메라. ★ wideangle의 camera_info는 틀림 (turret_description README "가정·미검증") |
| `/joint_states` | 터렛 관절(joint_state_broadcaster) + 바퀴(gz) |
| `/turret_position_controller/commands` | 터렛 위치 명령 `[pan, tilt]` rad, `std_msgs/Float64MultiArray` (활성) |
| `/turret_trajectory_controller/joint_trajectory` | 궤적 컨트롤러 (비활성으로 올림. 위치 컨트롤러와 동시에 못 씀) |
| `/cmd_vel` → `/odom`, `/tf` | 본체 바퀴 구동 (DiffDrive), `odom → base_footprint` |

손으로 움직여 보기:

```bash
ros2 topic pub --once /turret_position_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.0, 0.2775]}"   # 정후방 판 (tilt 15.9°)
ros2 topic pub --times 30 -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
```

## 파일

| 파일 | 내용 |
|---|---|
| `launch/sim.launch.py` | Gazebo + 로봇 소환 + ros2_control 컨트롤러 + 브리지 + RViz |
| `config/gz_bridge.yaml` | ros_gz_bridge 토픽 목록. 월드·로봇 이름이 바뀌면 바퀴 관절 상태 줄도 바꿀 것 |
| `worlds/turret_check.sdf` | 확인용 최소 월드: 바닥 + 불 판 2개 (정후방 1.5 m, 160° 방향 2.0 m). 전체 시험 월드는 4단계 |
| `rviz/sim.rviz` | 로봇 모델, TF, 터렛 카메라 영상 |

불 판에 그림이 안 보이면 텍스처가 없는 것: `turret_description/tools/make_fire_texture.py` (turret_description README "불 판").
