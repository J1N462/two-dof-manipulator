# results — 시뮬·실물 시험 결과

| 파일 | 내용 | 만든 것 |
|---|---|---|
| `aim_oneshot_<카메라>_<거리 추정>.csv` | 정지 상태 one-shot 조준 20회 (aim_range 월드) | `turret_aiming aim_eval` (4단계, 2026-11-27) |

| `aim_ab_<oneshot\|servo>_<카메라>.csv`, `aim_ab.png` | A one-shot·B 서보잉 비교, 판마다 7회 | `aim_eval mode:=oneshot\|servo`, `plot_ab.py` (5단계) |
| `mission_corridor_<정지 연결>_<조준>.csv` | corridor 미션: 출동마다 정지 요청·정지·안정·조준 시간, 지연, 조준 참값 | `sim.launch.py mission:=fake results_tag:=...` (6단계) |
| `mission_corridor_fire_<action\|person>.csv` | 조사까지 한 미션, 사람 인터록 시험 | `fire_enabled:=true` (7단계) |
| `aim_calibfile_servo_<카메라>.csv` | 서보잉, 레이저 기준점을 laser_calib 파일(10 형식)로 | 9단계 |

요약 표는 `src/turret_aiming/README.md`(조준), `src/turret_mission/README.md`(미션). 전부 **시뮬 결과, 실물 미검증**.
