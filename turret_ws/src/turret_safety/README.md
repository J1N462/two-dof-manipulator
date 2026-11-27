# turret_safety — 레이저 인터록

`/turret/laser_request`를 내는 유일한 노드. 조건·하드웨어 쪽 요구·시험 결과는 [docs/SAFETY.md](../../docs/SAFETY.md).

| 입력 | 출력 |
|---|---|
| `/turret/fire_request`, `/turret/arm_switch`, `/turret/estop`, `/turret/fire/confirmed`, `/turret/aim`, `/turret/joint_states`, `/turret/persons`, `/turret/status` | `/turret/laser_request` (20 Hz), `/turret/safety/status` (깨진 조건 목록) |

설정: `config/safety.yaml` (armed 파라미터는 기본 false). 시뮬 `sim.launch.py fire_enabled:=true`는 armed=true와 가짜 아밍 스위치 신호를 같이 냄.
시험: `python3 -m pytest src/turret_safety/test -q` (27개)
