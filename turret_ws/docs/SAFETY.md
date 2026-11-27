# 레이저 안전 (SAFETY)

**실물 레이저를 켜기 전에 이 문서의 "하드웨어 쪽 요구"가 모두 갖춰졌는지 하드웨어 담당과 확인할 것.**
지금까지의 확인은 전부 시뮬레이션이다 (실물 미검증).

## 전제

- 레이저는 **가시광 Class 2(출력 1 mW 미만) 이하**만 쓴다. 출력·등급을 모르는 모듈, Class 3R 이상은 쓰지 않는다
  (2026-11-27 기준 레이저 모듈의 출력·등급·위치 미확인 — TASK.md 4절)
- 레이저는 "진압 흉내" 표시용이다. 사람·동물·반사면(거울, 유리, 금속판) 쪽으로 향하게 두지 않는다
- 시험 중에는 레이저가 향하는 방향에 사람이 없게 하고, 목표판은 카메라 높이 이하에 둔다

## 소프트웨어 구조 (명령이 지나가는 길)

```
turret_mission ──/turret/fire_request──▶ turret_safety ──/turret/laser_request──▶ turret_driver ──▶ 레이저
 (SAFETY_CHECK·FIRE 상태에서만)           (조건 10개 전부)                          (연결 확인 3개)
```

- 레이저를 켤 수 있는 토픽(`/turret/laser_request`)은 **turret_safety만** 발행한다. turret_driver가 발행자 노드 이름을 확인해서,
  다른 노드가 하나라도 발행하면(이름을 아직 모르는 경우 포함) 레이저를 끈다
- 미션 상태머신에서 조사(FIRE)로 가는 전이는 **SAFETY_CHECK에서 나오는 것 하나뿐** (전이 표로 강제, 시험으로 확인)

## 켜는 조건 (turret_safety, 모두 만족할 때만. 하나라도 깨지면 그 즉시 OFF)

| 조건 | 내용 | 값 |
|---|---|---|
| armed | 아밍 파라미터 `armed=true` **그리고** 실물 아밍 스위치 입력 `/turret/arm_switch=true` (0.5 s 안에 다시 와야 함) | safety.yaml |
| fire_request | 미션이 조사 요청 중 | — |
| target | 목표가 N프레임 연속 확인됨 (`/turret/fire/confirmed`가 0.5 s 안, 비어 있지 않음) | N = fire_model.yaml confirm_frames (5) |
| aim_error | 조준 해가 valid이고 오차 ≤ 1.0° | safety.yaml max_aim_error_deg |
| tilt_down | 레이저가 수평보다 아래 (tilt > 0°) | turret.yaml laser_safety.max_tilt_for_laser_deg |
| no_person | **터렛이 멈춘 뒤 찍은 영상**으로 사람 검출을 2번 이상 했고 전부 0명. 사람 검출이 없거나 오래됐으면 막음 | safety.yaml min_person_frames, turret.yaml require_no_person |
| on_time | 1회 조사 ≤ 1 s. 넘으면 요청이 한 번 꺼질 때까지 다시 안 켬 | turret.yaml laser_safety.max_on_s |
| no_estop | `/turret/estop`이 true가 아님 (`require_estop_topic=true`면 신호가 계속 와야 함) | safety.yaml |
| keepout | 지금 자세가 금지 구역 tilt 상한 안 | turret.yaml keepout (지금은 없음) |
| driver | 드라이버 연결됨 (`/turret/status` 0.5 s 안, connected) | — |

입력이 0.5 s(`max_age_s`)보다 오래되면 그 조건은 깨진 것으로 본다 (막는 쪽).

## 드라이버의 마지막 관문 (turret_driver)

- 안전 노드의 요청이 0.2 s 안에 다시 와야 켜진 상태 유지
- 각도 명령이 0.5 s, 관절 피드백이 0.5 s 끊기면 OFF
- 허용 안 된 노드가 요청을 발행하면 OFF
- 종료(Ctrl-C·SIGTERM) 때 OFF를 먼저 보내고 끝남

## 하드웨어 쪽 요구 (하드웨어 담당과 확인할 것 — 소프트웨어만으로는 부족)

1. **워치독**: PC(드라이버)의 하트비트가 끊기면 MCU가 레이저를 스스로 끈다 (예: 0.3 s). 프로그램이 멈추거나 케이블이 빠져도 꺼져야 함
2. **전원·리셋 시 OFF**: MCU 부팅·리셋 직후 레이저 출력은 꺼진 상태 (핀 기본값 LOW, 풀다운)
3. **펌웨어 tilt 상한**: 펌웨어·다이나믹셀 각도 제한으로 수평보다 위(tilt < 0)를 향한 상태에서는 레이저가 안 켜지게
4. **비상정지가 레이저 전원을 직접 차단**: 소프트웨어를 거치지 않는 배선. `/turret/estop`은 보조
5. **아밍 스위치**: 실물 스위치(키 스위치 권장)를 켜야만 `/turret/arm_switch=true`가 나오게
6. 레이저 켜짐 표시(LED)를 사람이 볼 수 있는 곳에

## 시험

- 단위 시험 `src/turret_safety/test` 27개: 조건마다 깨면 OFF, 켜진 중에 하나라도 깨지면 즉시 OFF, 1 s 뒤 OFF·요청이 꺼져야 다시 허용,
  터렛이 돌기 전 영상의 '0명'으로는 통과 안 함, 비상정지 신호 필수 옵션
- 드라이버 시험 `src/turret_driver/test`: 요청·명령·피드백 끊김, 허용 안 된 발행자
- 상태머신 시험 `src/turret_mission/test`: FIRE로 가는 전이는 SAFETY_CHECK 하나뿐
- 시뮬 (2026-11-27, corridor 미션, `results/mission_corridor_fire_*.csv`)
  - 사람 없음: 불 판 2개 모두 약 1 s 조사, 참값으로 불 판에 맞음 (11~15 mm)
  - 사람을 fire_2 쪽 시야 안에 둠: fire_2 출동은 레이저가 한 번도 안 켜지고 "포기 (안전 조건 불만족: no_person)"
  - **고친 문제**: 처음에는 사람이 시야에 있는데 0.055 s 켜졌음 — 사람 검출(초당 5회)의 최근 결과가 터렛이 돌기 전 자세의 영상이었음 → no_person 조건 강화
  - **고친 문제**: 사람 검출(ONNX)이 모든 CPU 코어를 써서 불 검출이 초당 5장으로 떨어지고 조사 중 입력이 늦어 일찍 꺼졌음 → 스레드 분리·2스레드 제한

## 한계

- 카메라 시야 밖(또는 가장자리에 일부만 보이는) 사람은 못 본다. 빔 방향과 카메라 방향이 같아 빔 근처는 보이지만, 시험장 전체를 지키는 것은 아님
- 사람 검출은 COCO yolo11n (공개 모델). 앉은 사람·일부만 보이는 사람·어두운 곳에서 놓칠 수 있음 (실물 미검증)
- tilt 조건은 관절 각 기준. 로봇 본체가 기울면(경사로) 실제 빔은 수평보다 위일 수 있음
- 레이저 모듈 위치가 아직 가정값 (turret_description README "발사점")
