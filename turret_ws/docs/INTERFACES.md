# 인터페이스 (INTERFACES) — 팀원과 맞출 것

**팀 명세가 오기 전의 가정값이 많다** (표시 ★). 명세가 오면 yaml만 고치는 것을 목표로 했다.

## 1. 좌표·각도 약속

| 항목 | 약속 |
|---|---|
| pan | + = 위에서 볼 때 반시계(왼쪽). **pan 0° = 로봇 후방** (하드웨어 담당 확인 2026-11-27, URDF `mount_yaw = pi`) |
| tilt | + = 아래로 숙임. tilt 0° = 수평 |
| 단위 | ROS 토픽은 rad, turret_tools yaml은 도 |
| 관절 한계 (하드웨어) | pan ±45°, tilt −90° ~ +20° |
| 명령 한계 | pan ±44°, tilt −30° ~ +19° (turret_tools `turret.yaml` limits) |
| 화면 | u 오른쪽 +, v 아래 + |

## 2. TF 프레임

```
(map → odom: Nav2)   odom → base_footprint (팀)
base_footprint → base_link ─┬ lidar_link ★(임시 이름), imu_link, 바퀴   (본체: 임시 모델 → 팀 URDF로 교체)
                            └ turret_mount → [turret_pan_joint] turret_pan_link → [turret_tilt_joint] turret_tilt_link
                                  ├ turret_camera_link → turret_camera_optical_frame (z 앞, x 오른쪽, y 아래)
                                  ├ turret_nozzle_link (CAD 노즐 자리)
                                  └ turret_laser_link (x = 빔 방향, 위치 ★가정 = 노즐 자리)
```
터렛 프레임은 전부 `turret_` 접두사. 장착 위치 `mount_x 0.24, mount_y 0.08`(base_link 기준)은 ★추정.

## 3. 터렛 ↔ 내비게이션(미션)

| 이름 | 형식 | 방향 | 내용 |
|---|---|---|---|
| `/turret/scan_enable` | std_msgs/Bool | 미션 → 터렛 | true일 때만 스캔 (복귀 구간) |
| `/turret/stop_request` | std_msgs/Bool | 터렛 → 미션 | 불 발견, 멈춰 달라. 출동이 끝나면 false |
| `/turret/engage_fire` | turret_interfaces/action/EngageFire | 미션 → 터렛 | (액션 모드) 멈춘 뒤 호출. 결과: success, reason, duration_s, aim_error_deg |
| `/turret/robot_stopped` | std_msgs/Bool | 미션 → 터렛 | (토픽 모드) 멈췄음 |
| `/turret/resume_allowed` | std_msgs/Bool | 터렛 → 미션 | (토픽 모드) 재출발해도 됨, 1 s 동안 true |
| `/turret/mission_state` | turret_interfaces/MissionState | 터렛 → | 상태(SCAN, TRACK, STOP_REQUESTED, …)와 이유 |
| 로봇 자세 | nav_msgs/Odometry (`odom_topic`) | 미션 → 터렛 | ★ Nav2 위치 추정 토픽으로 맞출 것. 바퀴 odom만으로는 회전 뒤 크게 틀어질 수 있음 |

모드: `turret_mission nav_interface.mode` = action | topic | both(기본, 둘 다 받음).
가정값 ★: 복귀 속도 0.3 m/s, 감속 0.5 m/s², 정지 요청 → 감속 시작 지연 0.3 s (`turret_mission/config/mission.yaml`).
정지 요청은 "멈출 자리에서 불이 조준 범위(후방 ±38°, 1.5~3.5 m)에 들어올 때" 낸다 → 불이 조준 범위 밖이면 멈추지 않을 수 있다.
조준 범위 밖에서 멈춰야 한다면 미션 쪽에서 제자리 회전으로 불을 후방에 놓는 방법을 정해야 함 (TASK.md 4절).

## 4. 터렛 내부 토픽

| 이름 | 형식 | 발행 |
|---|---|---|
| `/turret/cmd_angles` | turret_interfaces/TurretCommand (pan, tilt rad) | turret_mission (그 밖의 노드는 시험용) |
| `/turret/joint_states`, `/turret/status`, `/turret/laser_state` | JointState, TurretStatus, Bool | turret_driver |
| `/turret/fire/detections`, `/turret/fire/confirmed`, `/turret/persons` | vision_msgs/Detection2DArray | fire_detector |
| `/turret/aim` | turret_interfaces/AimSolution | aim_solver |
| `/turret/fire_request` | Bool | turret_mission → turret_safety |
| `/turret/laser_request` | Bool | **turret_safety만** → turret_driver |
| `/turret/safety/status` | turret_interfaces/SafetyStatus | turret_safety |
| `/turret/arm_switch`, `/turret/estop` | Bool | ★ 하드웨어 (아밍 스위치, 비상정지) |

## 5. 터렛 하드웨어 인터페이스 (팀 담당) — turret_driver team backend

다른 노드는 turret_driver만 본다. 팀 인터페이스는 turret_tools `config/turret.yaml`의 `ros2:`로 맞춘다 (★ 지금은 가정값):

```yaml
ros2:
  joint_names: [turret_pan_joint, turret_tilt_joint]
  command: {topic: /turret/joint_command, type: sensor_msgs/msg/JointState}  # 또는 std_msgs/msg/Float64MultiArray,
                                                                              #    trajectory_msgs/msg/JointTrajectory
  state: {topic: /joint_states, type: sensor_msgs/msg/JointState}            # 실제 각도 피드백
  laser: {topic: /turret/laser, type: std_msgs/msg/Bool}
  heartbeat: {topic: /turret/heartbeat, type: std_msgs/msg/Empty}            # 10 Hz, 팀 펌웨어 워치독용
  unit: rad                       # rad | deg
  sign: {pan: 1, tilt: 1}         # 팀 쪽 + 방향이 우리와 반대면 -1
  zero_deg: {pan: 0.0, tilt: 0.0} # 우리 0°일 때 팀 쪽 값
  move_time_s: 0.5                # JointTrajectory일 때
```

변환: 우리 실제 각 → (turret_calib.yaml 있으면) 명령 각 → `sign × 값 + zero_deg` → 단위. 피드백은 거꾸로.
시험: 가짜 팀 노드로 단위 deg·부호 −1·영점 180°/−5°·JointTrajectory·보정 배율 0.97에서 왕복 일치 (turret_driver README).

**팀에 물어볼 것** (TASK.md 4절): 토픽·서비스 이름, 메시지 형식, 각도 단위·부호·영점, 실제 각도 피드백 유무·주기, 명령 주기,
레이저 켜는 방법, 하트비트·워치독 시간, 비상정지 배선, 레이저 모듈 위치·출력·등급.

## 6. 바꿔야 할 곳 요약

| 바뀌면 | 고칠 곳 |
|---|---|
| 팀 터렛 인터페이스 명세 | turret_tools `config/turret.yaml` `ros2:` |
| 팀 본체 URDF | `turret_description/urdf/robot_base_placeholder.xacro` 교체, `robot.urdf.xacro` 장착 위치, `check_turret.py` 다시 |
| 레이저 모듈 위치 | `turret.xacro` `laser_xyz` → `check_turret.py` → turret_tools 10 다시 |
| 미션 쪽 정지 방식·속도 | `turret_mission/config/mission.yaml` (`nav_interface.mode`, `stop.*`, `odom_topic`) |
| 카메라 영상 토픽 | `real.launch.py image_topic:=...` |
