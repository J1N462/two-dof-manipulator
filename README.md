# two-dof-manipulator — 2차사고 방지 로봇의 2축 터렛

캡스톤 "2차사고 방지 안전로봇"의 **터렛 서브시스템** 소프트웨어.
로봇이 복귀하면서 카메라로 좌우를 훑어 **불 모형을 찾고**, 로봇이 멈춘 뒤 pan·tilt 2축 터렛으로
**조준**해서 안전 조건을 모두 만족할 때만 **레이저를 짧게 비춘다** (진압 흉내).

## 폴더

| 폴더 | 내용 | 안내 |
|---|---|---|
| `turret_ws/` | ROS 2 Jazzy 워크스페이스: URDF, Gazebo 시뮬, 검출·조준·안전·상태머신·하드웨어 어댑터 노드 | [turret_ws README](turret_ws/README.md) |
| `turret_tools/` | ROS 없이 쓰는 현장 도구: 카메라(어안)·터렛·레이저 보정, 불 모형 인쇄, 검출 데이터·학습·평가, 조준 점검 | [turret_tools README](turret_tools/README.md) |

ROS 노드는 `turret_tools/config/*.yaml`(보정값, 검출 설정)을 그대로 읽는다.

빌드는 `turret_ws/build.sh` (시스템 파이썬 고정), 시뮬 실행은 [turret_bringup README](turret_ws/src/turret_bringup/README.md).

## 저장소에 없는 것

- **불 그림 `turret_tools/assets/emoji/fire.png`** (AI로 생성한 그림, 비공개)와 그것으로 만든 파일
  (인쇄 PDF `turret_tools/prints/fire_target_*.pdf`, Gazebo 텍스처 `fire_board.png`).
  그림을 넣은 뒤 각 README의 명령으로 다시 만든다.
- **CAD 메시 `turret_ws/src/turret_description/meshes/*.stl`** 과 CAD 원본(`cad/`). 최종 STEP이 있으면
  `tools/cad_to_urdf.py`로 만들고, 없으면 `use_meshes:=false`(단순 모양)로 실행한다
- 학습 데이터·모델(`dataset/`, `models/`, `*.onnx`), 빌드 산출물

## 현재 상태 (2026-11-27)

- 시뮬(Gazebo Harmonic)에서 전체 파이프라인 동작: 검출(HSV) → 정지 요청 → 조준(one-shot·서보잉) → 안전 인터록 → 레이저 조사 → 재출발 허용.
  결과 표·한계·**실물 미검증 항목 목록**은 [turret_ws README](turret_ws/README.md)
- 불 검출은 학습 전이라 HSV(+ 색·모양 거르기). 학습한 `fire.onnx`가 생기면 설정만으로 YOLO로 바뀜
- 팀 터렛 인터페이스·레이저 모듈 명세는 아직 없음 → 가정값(yaml)으로 만든 틀. 팀원과 맞출 것은 [INTERFACES](turret_ws/docs/INTERFACES.md),
  레이저를 켜기 전 확인할 것은 [SAFETY](turret_ws/docs/SAFETY.md)
