# turret_driver — 터렛 하드웨어 어댑터

다른 노드는 이 노드만 본다. 백엔드(mock / sim / team)를 바꿔도 위쪽 노드는 그대로다.

## 인터페이스

각도 약속: pan + = 위에서 볼 때 반시계(왼쪽), tilt + = 아래로 숙임, 단위 rad. **pan 0° = 로봇 후방.**

| 이름 | 방향 | 형식 | 내용 |
|---|---|---|---|
| `/turret/cmd_angles` | 입력 | `turret_interfaces/TurretCommand` | 목표 각도. 받은 뒤 한계·금지 구역을 다시 적용 |
| `/turret/laser_request` | 입력 | `std_msgs/Bool` | **안전 노드(`turret_safety`)만 발행.** 다른 노드가 발행하면 레이저 OFF. 0.2 s 안에 다시 보내야 유지 |
| `/turret/joint_states` | 출력 | `sensor_msgs/JointState` | 실제 각도 (mock: 흉내 모델, sim: Gazebo 관절) |
| `/turret/status` | 출력 | `turret_interfaces/TurretStatus` | 연결, 실제·목표 각도, 잘림 여부, 이동 중, 레이저 상태와 꺼진 이유 |
| `/turret/laser_state` | 출력 | `std_msgs/Bool` | 드라이버가 실제로 켠 레이저 상태 (시뮬 표시·기록) |

## 백엔드

| backend | 하는 일 |
|---|---|
| `mock` | 하드웨어 없이. 명령을 흉내 모델(지연 `motion.delay_s` + 축별 최대 속도 `motion.max_vel_deg_s`)로 움직인 값을 상태로 돌려줌 |
| `sim` | Gazebo의 `/turret_position_controller/commands`로 보냄. 목표를 흉내 모델로 다듬어 보내므로 모터 속도·지연이 시뮬에도 반영됨. 피드백은 `/joint_states` |
| `team` | 팀 터렛 인터페이스. **10단계에서 구현** (명세 대기). turret_tools `turret.yaml`의 `ros2:`(단위·부호·영점·관절 이름)와 같은 방식 |

## 안전 관련 동작

- 관절 한계·금지 구역: turret_tools `config/turret.yaml`의 `limits`, `keepout`을 그대로 읽어 적용 (금지 구역 판정은 `turret_backend.in_keepout` 그대로).
  흉내 모델로 움직이는 중간 자세에도 적용 → 금지 구역을 숙인 채 가로지르지 않음
- 레이저는 아래를 **모두** 만족할 때만 ON. 하나라도 깨지면 바로 OFF (`/turret/status`의 `laser_off_reason`)
  - 안전 노드의 요청이 true이고 0.2 s 안에 다시 옴
  - `/turret/laser_request` 발행자가 전부 `allowed_laser_nodes`(기본 `turret_safety`)
    (노드 이름을 아직 모르는 순간 `_NODE_NAME_UNKNOWN_`도 허용 안 함 → 시작 직후 잠깐 OFF일 수 있음, 안전한 쪽)
  - 각도 명령이 0.5 s 안에 옴, 관절 피드백이 0.5 s 안에 옴
- 조준 오차·사람·tilt 방향 같은 판단은 `turret_safety`가 한다. 드라이버는 연결이 살아 있는지만 본다
- 종료(SIGINT·SIGTERM) 때 레이저 OFF를 먼저 발행하고 끝냄

## 실행

```bash
ros2 launch turret_driver driver.launch.py                 # mock
ros2 launch turret_bringup sim.launch.py                   # sim (드라이버 포함, backend sim)
ros2 topic pub -r 20 /turret/cmd_angles turret_interfaces/msg/TurretCommand "{pan: 0.3, tilt: 0.1}"
ros2 topic echo /turret/status
```

설정: `config/driver.yaml` (시간 제한·응답 흉내 값은 전부 **가정값**. 팀 명세·실측이 오면 바꿀 것)

## 시험 (2026-11-27)

`python3 -m pytest src/turret_driver/test -q` — 18개 통과: 한계, 금지 구역(겹침·밖), turret_tools `Turret.clamp`와 같은 결과(무작위 500개),
흉내 모델(지연·속도 한계·금지 구역 통과 중), 레이저 관문 조건별, 발행자 확인, 팀 인터페이스 단위·부호·영점 왕복.

통합 시험 (mock / sim, 시뮬 전용·실물 미검증):

| 항목 | mock | sim |
|---|---|---|
| pan 0→40° 도착 (상태 `in_motion=False`까지, 벽시계) | 0.44 s | 0.49 s |
| 흉내 모델 예상 | 0.383 s (지연 0.05 + 40/120) | 같음 |
| 각도 명령 멈춘 뒤 레이저 OFF | 0.50 s | 0.60 s |
| 허용 안 된 노드가 레이저 요청 | 즉시 OFF, 멈추면 다시 ON | 같음 |
| 한계 밖 명령 pan 70° tilt 40° | 44°, 19°로 잘림 | 같음 |
| 종료 시 레이저 OFF 발행 | 확인 | 확인 |

sim 단계별 시각 (pan 0→40°): 드라이버 목표 출발 139 ms → gz 관절 출발 159 ms → 목표 도달 475 ms → gz 관절 도달 495 ms.
(gz_ros2_control `position_proportional_gain`이 기본 0.1일 때는 gz 관절이 목표보다 약 360 ms 늦었음 → `turret_description/config/controllers.yaml`에서 1.0으로)
