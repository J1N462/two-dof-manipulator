# turret_description — 터렛 URDF (CAD 기준)

하드웨어 담당의 Fusion CAD **`spray_turret.step` (2026-11-24, v23)** 에서 치수·메시·질량을 가져온 터렛 모델.
치수는 `tools/cad_to_urdf.py`가 STEP에서 자동으로 뽑는다. **CAD가 바뀌면 손으로 고치지 말고 스크립트를 다시 돌린다.**

**발사 장치는 레이저로 확정** (2026-11-27). CAD의 캔(`dummy_spray`)과 AX-12 누름 서보는 모양만 있는 더미다.
안전 인터록·조준(직선 빔)·레이저 보정은 레이저 기준이다. **레이저 모듈 위치는 아직 모름 → 하드웨어 담당 확인 필요** (아래 "발사점").

모델 그림은 저장소에 없다 (CAD 메시가 보이므로). 메시가 있으면 로컬에서 `tools/preview.py`로 생성:
`python3 tools/preview.py --tilt 16 --turret-only --out turret_preview_tilt16.png`

## 저장소에 없는 것 (비공개)

| 파일 | 이유 | 만드는 법 |
|---|---|---|
| `meshes/*.stl` | 하드웨어 담당 CAD에서 나온 메시 | 최종 STEP이 있으면 `tools/cad_to_urdf.py`로 생성 (아래 "CAD가 바뀌었을 때"). **없으면 `use_meshes:=false`로 실행** |
| `turret_preview*.png` | CAD 메시가 보이는 그림 | 메시가 있으면 `python3 tools/preview.py ... --out turret_preview_<이름>.png` |
| `models/fire_board/materials/textures/fire_board.png` | 불 그림(AI 생성)이 비공개 | `turret_tools/assets/emoji/fire.png`를 넣은 뒤 `python3 tools/make_fire_texture.py` (아래 "불 판") |

CAD 원본(`~/dev/capstone/cad/spray_turret.step`, Fusion 원본 `spray_turret.f3z`)도 저장소에 없다.

## 실행

```bash
ros2 launch turret_description display.launch.py                  # RViz + 관절 슬라이더 (CAD 메시)
ros2 launch turret_description display.launch.py cam_model:=wideangle
ros2 launch turret_description display.launch.py use_meshes:=false   # 메시가 없을 때: 부품별 상자·원기둥
python3 tools/check_turret.py --aim-h 0.20 --write-keepout config/keepout_from_urdf.yaml   # 설계 점검 (메시 없어도 됨)
python3 tools/preview.py --pan 30 --tilt 20 --out p.png [--turret-only]                   # ROS 없이 그림 (메시 필요)
```

- `use_meshes` (기본 `true`): `false`면 시각 모양을 부품별 단순 상자(캔은 원기둥)로 그린다. 크기는 충돌 상자와 같다.
  충돌 모양(collision)은 어느 쪽이든 같은 상자라서 점검·시뮬 결과는 같다.
- `preview.py`는 STL을 직접 읽으므로 메시가 있어야 한다.
- **RViz(Jazzy, rviz_default_plugins 14.1)는 한 링크 안의 visual에 모두 같은 색을 칠한다** (링크의 첫 visual 색).
  그래서 `turret_tilt_link`가 메시 모드에서는 파랑(카메라 색) 한 가지, `use_meshes:=false`에서는 검정(모터 색) 한 가지로 보인다.
  URDF의 색은 맞게 들어 있다 (urdfdom으로 visual별 색 확인). visual마다 색을 직접 적거나 재질 이름을 다르게 해도 같았다 (2026-11-27 실험).

## CAD가 바뀌었을 때

CAD 변환 도구는 ROS·시스템 파이썬과 섞지 말고 **별도 가상환경**에서 돌린다 (`tools/requirements-cad.txt`).
`cadquery-ocp`는 **7.8.1.1.post1**로 고정 (8.0은 `TDF_LabelSequence`가 없어서 실행 안 됨).

```bash
cd ~/dev/capstone/turret_ws/src/turret_description
python3 -m venv ~/.venvs/turret_cad
~/.venvs/turret_cad/bin/pip install -r tools/requirements-cad.txt          # 1. CAD 환경 (처음 한 번)
~/.venvs/turret_cad/bin/python tools/cad_to_urdf.py ~/dev/capstone/cad/spray_turret.step --out .
                                                                           # 2. 메시·turret_cad.xacro·자기 간섭 금지 구역·cad_report.txt
source /opt/ros/jazzy/setup.bash
python3 tools/check_turret.py --write-keepout config/keepout_from_urdf.yaml   # 3. 상판·라이다와 합친 금지 구역 + 점검
# 4. config/keepout_from_urdf.yaml 의 keepout을 turret_tools/config/turret.yaml 의 keepout에 붙여 넣기
```

- 캔·카메라 질량은 가정값이다. 실물을 달아보면 `--can-mass 0.42` 같은 옵션으로 다시 실행
- 부품 이름이 바뀌면 `cad_to_urdf.py` 맨 위 `PARTS`(부품 → 링크 배정)만 고친다
- 스크립트가 자동으로 찾는 것: pan·tilt 축(다이나믹셀 혼의 원통축), 앞 방향(카메라 렌즈축), 카메라 위치(렌즈 앞면 중심)
- Fusion은 Y가 위라서 CAD (x, y, z) → URDF (y, z, x)로 바꾼다
- 2026-11-27 확인: 이 STEP으로 다시 생성한 메시·`keepout_self_cad.yaml`·`cad_report.txt`가 저장소 값과 완전히 같음
  (`turret_cad.xacro`는 `use_meshes` 분기만 추가)

## 구조 (CAD 그대로)

| 링크 | CAD 부품 | 원점 |
|---|---|---|
| `turret_mount` | pan 모터 MX-106 (상판에 고정) | pan 축 위, 모터 바닥면 |
| `turret_pan_link` | neck_mount (U자 브래킷) | pan 혼 윗면 (바닥에서 55.3 mm) |
| `turret_tilt_link` | tilt 모터 몸통, 106_mount, spray_mount, 세운 캔(더미), 덮개, AX-12(더미), 기어, nozzle_press, 카메라 | tilt 축 위 (혼 윗면에서 34.5 mm) |
| `turret_camera_link` | cam v1 (모양만 있는 더미) | 렌즈 앞면 중심: tilt 축에서 앞 143.2, 오른쪽 0.7, 위 59.7 mm |
| `turret_nozzle_link` | — (CAD에 구멍 없음) | CAD 노즐 자리 **가정**: 캔 윗면 높이, nozzle_press 앞면 (앞 79.8, 위 208.5 mm) |
| `turret_laser_link` | — | **발사점(레이저)**. 위치 모름 → 지금은 노즐 자리로 가정 (`turret.xacro`의 `laser_xyz`). **하드웨어 담당 확인 필요** |

AX-12(캔 누름)는 관절로 넣지 않았다. 숙여지는 부분의 일부로만 들어 있다.

### 발사점 (레이저)

- 조준·금지 구역·안전 계산이 모두 `turret_laser_link`를 쓴다. 빔 방향 = 이 프레임의 x축, 카메라와 평행하다고 가정
- 레이저 모듈 위치가 정해지면 `turret.xacro`의 `laser_xyz`(tilt 관절 기준, 앞·왼쪽·위 [m])만 바꾼다
- 카메라와 레이저의 실제 차이(시차)는 turret_tools `10_calib_laser.py`로 잰다

## 약속 (turret_tools와 같음, v0.2에서 바뀌지 않음)

| 항목 | 약속 |
|---|---|
| pan (`turret_pan_joint`) | + = 위에서 볼 때 반시계 = 왼쪽으로 돎 |
| tilt (`turret_tilt_joint`) | + = 아래로 숙임 |
| pan 0°·tilt 0° | CAD에 그려진 자세 = 캔이 세워진 ㅗ 자세. 카메라·발사점이 수평으로 **로봇 후방**을 봄 (`mount_yaw = pi`, 하드웨어 담당 확인 2026-11-27) |
| 카메라 광학 프레임 | `turret_camera_optical_frame`: z 앞, x 오른쪽, y 아래 |
| 발사점 | `turret_laser_link`: x = 빔 방향 |

터렛 프레임은 전부 `turret_`로 시작한다. 팀 URDF의 `camera_link`, 라이다 프레임과 겹치지 않게 하려고.

## 관절 한계와 금지 구역

**pan 0° = 로봇 후방** (하드웨어 담당 확인 2026-11-27). 한계는 하드웨어 가동 범위를 쓴다.

| 구분 | pan | tilt (+ = 아래) | 어디에 |
|---|---|---|---|
| URDF 관절 한계 (하드웨어 가동 범위) | ±45° | −90° ~ +20° | `urdf/turret.xacro` |
| 명령 한계 (1° 안쪽, 위로는 −30°로 묶음) | ±44° | −30° ~ +19° | turret_tools `config/turret.yaml` `limits` |
| 금지 구역 | **없음** | — | `turret.yaml` `keepout: []` |

CAD 메시 간섭(0.5 mm보다 가까우면 닿음)은 교차 확인용이다. 하드웨어 범위가 그 안쪽이라 지금은 금지 구역이 필요 없다.

| 무엇과 닿나 (CAD) | 닿는 각도 | 하드웨어 범위와 비교 |
|---|---|---|
| tilt 쪽 부품 ↔ neck_mount (pan과 무관) | 아래로 +34°, 위로 −83° | 아래 +20°는 안쪽. 위 −90°는 CAD상 −83°에서 0.4 mm 간격이지만 실물 사진에서 −90° 자세 확인 |
| spray_mount·캔 아래 ↔ pan 모터 (pan ±55° 안에서) | +29° ~ +34° | +20°보다 큼 → 해당 없음 (`config/keepout_self_cad.yaml`는 참고로 남김) |
| 상판·라이다 (본체 임시 모델) | 범위 안에서는 안 닿음 | 본체 URDF가 오면 `check_turret.py`로 다시 계산 |

**조준 가능 방향은 로봇 후방 ±44°뿐이다.** 옆(90°)은 카메라 화각으로 발견만 할 수 있고 조준은 못 한다.

## 불 판 (`models/fire_board/`)

시연용 불 모형(인쇄한 불 그림을 단색 판에 붙여 세운 것)과 같은 모양.

- 판 0.25 m(가로) × 0.30 m(세로), 판 색 RGB (238, 238, 236), 판 중심 높이 0.20 m (`model.sdf`의 board pose)
- 그림 = `turret_tools/assets/emoji/fire.png` (AI로 생성한 불 그림). 그림에서 투명하지 않은 부분(alpha > 16)의
  높이가 0.15 m가 되게 판 가운데에 붙임. 지금 그림 기준 가로 약 0.126 m
- 텍스처 `materials/textures/fire_board.png`: 500 × 600 px, 1 px = 0.5 mm (그림 252 × 300 px)
- **불 판은 로봇에서 1.5 m 이상, 후방 ±44° 안에 둔다.** 판 중심 0.20 m를 겨누려면 1.5 m에서 tilt 약 +15.9°,
  1.25 m에서 +19.0°(명령 한계 +19°와 같아 여유 없음), 1.0 m에서 +23.6°(한계 넘음)가 필요하다
  (`check_report.txt` ⑤). `check_turret.py`의 기본 `--aim-h`는 0.20 그대로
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

## 파일

| 파일 | 내용 |
|---|---|
| `urdf/robot.urdf.xacro` | 본체 + 터렛 조립. `sim_mode` mock·gazebo·real, `cam_model` pinhole·wideangle, `use_meshes` true·false |
| `urdf/turret.xacro` | 터렛 관절·프레임, 사람이 정하는 값(pan 한계, 발사점, 카메라 설정, `use_meshes`), Gazebo 카메라 |
| `urdf/turret_cad.xacro` | **자동 생성**. 관절 위치, 카메라·노즐 위치, 링크별 메시(또는 단순 모양)·충돌 상자·관성 |
| `urdf/robot_base_placeholder.xacro` | 본체 임시 모델. 팀 URDF가 오면 통째로 교체 |
| `urdf/turret_ros2_control.xacro` | 관절 2개 ros2_control (바뀌지 않음) |
| `meshes/*.stl` | **자동 생성, 저장소에 없음**. 링크 좌표계, m 단위 (모터·출력물·캔·카메라 색 구분) |
| `config/keepout_self_cad.yaml` | **자동 생성**. 터렛 자기 간섭 금지 구역 |
| `config/keepout_from_urdf.yaml` | 자기 간섭 + 상판·라이다를 합친 금지 구역 → turret_tools `turret.yaml` |
| `config/controllers.yaml` | 시뮬용 컨트롤러 (위치 / 궤적), gz 위치 게인 |
| `models/fire_board/` | Gazebo용 불 판 (위 "불 판") |
| `tools/cad_to_urdf.py` | STEP → 위 자동 생성 파일들 |
| `tools/requirements-cad.txt` | `cad_to_urdf.py` 전용 가상환경 패키지 |
| `tools/check_turret.py` | 방향 약속, 높이, 금지 구역, 조준 가능 범위, 라이다 가림 |
| `tools/make_fire_texture.py` | 불 그림(`turret_tools/assets/emoji/fire.png`)으로 불 판 텍스처 `fire_board.png` 생성 |
| `tools/preview.py` | ROS 없이 모델 그림 (메시 필요) |
| `cad_report.txt`, `check_report.txt` | `cad_to_urdf.py`, `check_turret.py`의 결과 |

Gazebo 실행은 `turret_bringup`의 `sim.launch.py` (메시·불 판 경로 `GZ_SIM_RESOURCE_PATH`를 launch가 설정).
직접 띄울 때 메시가 안 보이면: `export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:<ws>/install/turret_description/share`

## 이번에 바뀐 것 (v0.3)

- 사진 추정 치수(가로 원통 + 레이저) → **CAD 치수와 메시**(세운 캔 + AX-12 누름, 둘 다 더미). 관절·프레임 이름과 부호 약속은 그대로라 ros2_control·컨트롤러·turret_tools 코드는 안 바뀜
- `turret_nozzle_link` 추가, `turret_laser_link` 부모를 카메라 → `turret_tilt_link`로 (문서의 TF 트리와 맞춤)
- tilt 한계 −30~+60° → **−78~+29°** (CAD 자기 간섭)
- 질량·관성을 CAD 부피로 계산 (모터는 데이터시트, 캔·카메라·출력물 밀도는 가정)
- `check_turret.py`: 원통 하나 대신 충돌 상자로 간섭 계산, 자기 간섭 금지 구역과 합침, 조준 표에 금지 구역 표시
- `preview.py`: STL 메시 그리기
- STEP과 교차 검증: URDF 순기구학으로 조립한 메시가 STEP 배치와 0.001 mm 이내로 일치
- (2026-11-27 합치기) 발사 장치 레이저 확정, 메시 비공개 + `use_meshes` 인자, `requirements-cad.txt`,
  불 판 텍스처를 AI 불 그림으로 (`make_fire_texture.py`), CMake는 `meshes/`가 있을 때만 설치
- (2026-11-27 영점·범위) pan 0° = 로봇 후방(`mount_yaw = pi`), 관절 한계를 하드웨어 가동 범위(pan ±45°, tilt −90~+20°)로,
  금지 구역 없음, `check_turret.py` 조준 풀이를 장착 방향 기준으로. 미리보기 그림은 저장소에서 뺌

## 점검 결과 요약 (`check_report.txt`)

- 방향 약속 전부 OK
- 높이 (본체 임시 모델 기준): tilt 축 0.41 m, 카메라 0.47 m, 발사점 0.62 m. 발사점(가정 위치)이 카메라보다 15 cm 위라 시차가 큼 → 10번 레이저 보정으로 처리
- 금지 구역 없음 (하드웨어 tilt 한계 +20°가 CAD 간섭 각도보다 안쪽)
- 판 중심 0.20 m일 때 필요한 tilt: 1.0 m +23.6°(한계밖), 1.25 m +19.0°, 1.5 m +15.9°, 2.0 m +11.9°, 3.0 m +8.0°
  → 불 판은 1.5 m 이상
- 조준 가능 방향: 로봇 기준 후방 ±44° (명령 한계). 표의 90°와 225°는 pan 한계 밖
  (정확히 ±45°는 경계: 레이저가 0.7 mm 옆에 있어 135°는 pan −44.97°, 225°는 +45.03° → 명령 한계 ±44°라 둘 다 실제로는 불가)
- 0.5 m 후방은 빔이 차체를 지나감(가림)
- pan 모터가 라이다 스캔 평면을 약 13° 가림 (방향 +7° 쪽) → 내비게이션 담당에게 알림

## 가정·미검증

- **레이저 모듈 위치**: 아직 모름 → **하드웨어 담당 확인 필요**. 지금은 CAD 노즐 자리(캔 윗면 높이, nozzle_press 앞면)로 가정.
  위치가 바뀌면 높이·시차·조준 가능 범위가 달라지므로 `laser_xyz`를 고친 뒤 `check_turret.py`를 다시 실행
- 빔 방향: 앞으로 수평(카메라와 평행)이라고 가정 → 10번 레이저 보정으로 실제 차이를 잼
- turret_mount 아래면이 상판 윗면에 그대로 놓인다고 가정 (CAD에 상판이 없음). 장착 위치 `mount_x`, `mount_y`는 아직 추정
- 질량: 캔(더미) 350 g, 카메라 30 g, 출력물 600 kg/m³ 가정 → 실물을 달아 `--can-mass` 등으로 다시 실행
- Gazebo (2026-11-27, `turret_bringup sim.launch.py headless:=true`로 자동 점검. 시뮬 전용, 실물 미검증):
  - ✔ 카메라 영상 `/turret/image_raw` 1280×720 rgb8 (pinhole·wideangle 둘 다), 정보 `/turret/camera_info`.
    xacro는 30 fps인데 ROS에서 약 20.6 Hz로 들어옴 (실시간 배율 1.0. 원인 미확인 — 브리지 또는 렌더링)
  - ✔ pinhole `camera_info`: K fx = fy 448.1, cx 640, cy 360 (= 수평 화각 110°), frame `turret_camera_optical_frame`
  - ✘ **wideangle `camera_info`는 쓸 수 없음**: 크기는 1280×720인데 K가 320×240 기준(fx 277, cx 160, cy 120)이고
    모델이 plumb_bob, D = 0 (equidistant 아님). 영상 frame_id도 `safety_robot/turret_tilt_link/turret_camera`(gz 내부 이름).
    → 광각 시뮬에서는 이 토픽 대신 별도 camera_info(equidistant)와 frame 이름을 써야 함 (검출 단계에서 처리)
  - ✔ 영상이 어안처럼 휨 (wideangle에서 지평선이 휨). 실제 투영식이 equidistant와 맞는지는 아직 안 잼
  - ✔ 위치 컨트롤러 명령 → `/joint_states`: pan 0/−20/+30°, tilt +15.9/+11.9/−10° 그대로 (3 s 기다린 뒤)
  - gz_ros2_control 위치 인터페이스는 비례 게인(`position_proportional_gain`, 기본 0.1)으로 따라감 → 40° 계단에 약 0.36 s 늦음.
    `config/controllers.yaml`에서 1.0으로 올려 약 20 ms로 줄임. 모터 응답(지연·최대 속도)은 turret_driver가 흉내 냄
  - ✔ `/cmd_vel` 0.3 m/s 3 s → `/odom` x 약 0.90 m, tf `odom → base_footprint`, 바퀴 tf(`base_link → left_wheel`) 정상
  - ✔ 메시 경로 오류 없음, `use_meshes:=false`도 정상 실행
  - ✔ 불 판 그림 방향: 처음엔 **90° 누워 있었음** → `model.sdf` 평면 회전을 고침. 지금 불꽃 끝이 위, 좌우 뒤집힘 없음
  - ✔ 방향: pan −20°에서 160° 방향 판이 화면 가운데, pan 0°에서 정후방 판이 가운데 근처 (pan 0° = 후방 확인)
  - 카메라 아래쪽에 **로봇 자기 몸체(상판·라이다)가 보임** (tilt +16°에서 화면 아래 약 1/3). 본체 임시 모델 기준이라 팀 URDF가 오면 다시 볼 것
  - 남은 것: Gazebo 창·RViz에서 사람이 눈으로 확인 (메시 모양, `use_meshes:=false` 단순 모양 위치)
