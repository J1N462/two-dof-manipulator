# results — 시뮬·실물 시험 결과

| 파일 | 내용 | 만든 것 |
|---|---|---|
| `aim_oneshot_<카메라>_<거리 추정>.csv` | 정지 상태 one-shot 조준 20회 (aim_range 월드) | `turret_aiming aim_eval` (4단계, 2026-11-27) |

| `aim_ab_<oneshot\|servo>_<카메라>.csv`, `aim_ab.png` | A one-shot·B 서보잉 비교, 판마다 7회 | `aim_eval mode:=oneshot\|servo`, `plot_ab.py` (5단계) |

요약 표는 `src/turret_aiming/README.md` "시뮬 결과". 전부 **시뮬 결과, 실물 미검증**.
