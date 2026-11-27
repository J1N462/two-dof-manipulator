#!/usr/bin/env python3
"""시험 월드(SDF)와 참값 목록(yaml)을 같은 값으로 만든다 — 판 위치를 두 곳에 따로 적지 않게
  python3 tools/make_worlds.py            # worlds/aim_range.sdf, worlds/corridor.sdf, config/<월드>_targets.yaml

aim_range : 정지 조준 시험장 (4·5단계). 로봇 원점·yaw 0, 판은 pan 축에서 방향·거리로 배치
corridor  : 미션 시험 (6·7단계). 로봇이 x 0 → 5 m 갔다가 돌아서 돌아옴. 판은 복도 양쪽 벽 가까이
"""
import math
import os

import yaml

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
P = (0.24, 0.08)                     # pan 축 (로봇 base_footprint 기준)
BOARD = {"center_z": 0.20, "front_x": 0.0031, "half_w": 0.125, "half_h": 0.15}
PERSON_URI = "https://fuel.gazebosim.org/1.0/OpenRobotics/models/Standing person"

HEADER = """    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <scene>
      <ambient>{ambient} {ambient} {ambient} 1</ambient>
      <background>0.8 0.85 0.9 1</background>
      <shadows>true</shadows>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>{light_dir}</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry></collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <material><ambient>0.55 0.55 0.55 1</ambient><diffuse>0.55 0.55 0.55 1</diffuse></material>
        </visual>
      </link>
    </model>
"""


def wall(name, x, y, sx, sy, yaw=0.0):
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} 0.5 0 0 {yaw}</pose>
      <link name="link">
        <collision name="c"><geometry><box><size>{sx} {sy} 1.0</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>{sx} {sy} 1.0</size></box></geometry>
          <material><ambient>0.85 0.82 0.75 1</ambient><diffuse>0.85 0.82 0.75 1</diffuse></material></visual>
      </link>
    </model>"""


def include(name, model, x, y, yaw, note):
    return f"""    <include>
      <uri>model://{model}</uri>
      <name>{name}</name>
      <pose>{x} {y} 0 0 0 {yaw}</pose>   <!-- {note} -->
    </include>"""


def red_cylinder(x, y, note):
    return f"""    <!-- 빨간 원기둥 (소화기 흉내, 지름 0.16 m 높이 0.5 m): {note} -->
    <model name="red_cylinder">
      <static>true</static>
      <pose>{x} {y} 0.25 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><cylinder><radius>0.08</radius><length>0.5</length></cylinder></geometry></collision>
        <visual name="v"><geometry><cylinder><radius>0.08</radius><length>0.5</length></cylinder></geometry>
          <material><ambient>0.8 0.05 0.05 1</ambient><diffuse>0.8 0.05 0.05 1</diffuse></material></visual>
      </link>
    </model>"""


def person(x, y, yaw, note):
    return f"""    <!-- 사람 모형 (레이저 인터록 시험용): {note} -->
    <include>
      <uri>{PERSON_URI}</uri>
      <name>person_1</name>
      <pose>{x} {y} 0 0 0 {yaw}</pose>
    </include>"""


def write(name, comment, body, targets, spawn, objects, light_dir="-0.4 0.2 -0.9", ambient=0.6):
    sdf = f"""<?xml version="1.0"?>
<!--
{comment}
  ★ tools/make_worlds.py 가 만든 파일. config/{name}_targets.yaml 과 같은 값 — 손으로 고치지 말고 스크립트를 고칠 것
  사람 모형: Gazebo Fuel "Standing person" (처음 실행 때 인터넷으로 받아 ~/.gz/fuel 에 저장)
-->
<sdf version="1.9">
  <world name="{name}">
{HEADER.format(light_dir=light_dir, ambient=ambient)}
{body}
  </world>
</sdf>
"""
    with open(os.path.join(HERE, "worlds", f"{name}.sdf"), "w", encoding="utf-8") as fh:
        fh.write(sdf)
    cfg = {"world": name, "robot_spawn": spawn, "board": BOARD, "targets": targets, "objects": objects}
    with open(os.path.join(HERE, "config", f"{name}_targets.yaml"), "w", encoding="utf-8") as fh:
        fh.write(f"# {name} 월드의 판 위치 (월드 좌표). worlds/{name}.sdf 와 같은 값 — tools/make_worlds.py 가 만듦\n"
                 "# board.center_z = 판(그림) 중심 높이, front_x = 판 원점에서 그림 평면까지 (model.sdf front visual pose x),\n"
                 "# half_w/half_h = 판 반폭·반높이. 레이저 참값 계산(laser_truth)이 씀. objects = 판이 아닌 물체(오탐 확인용)\n")
        yaml.safe_dump(cfg, fh, allow_unicode=True, sort_keys=False)


def aim_range():
    def place(bearing, dist):
        b = math.radians(bearing)
        return round(P[0] + dist * math.cos(b), 4), round(P[1] + dist * math.sin(b), 4), round(math.radians(bearing - 180.0), 6)
    items = [("fire_1", "fire_board", 180, 1.5), ("fire_2", "fire_board", 155, 2.2), ("fire_3", "fire_board", 205, 3.0),
             ("apple_1", "confuser_apple", 170, 2.6), ("stop_1", "confuser_stop", 195, 1.8)]
    body, targets = [], []
    body.append("    <!-- 칸막이: 뒤쪽 벽(x = −3.6)과 왼쪽 벽(y = +2.2). 높이 1.0 m, 연한 베이지 -->")
    body.append(wall("wall_back", -3.6, 0, 0.05, 5.0))
    body.append(wall("wall_left", -1.2, 2.2, 4.8, 0.05))
    body.append("")
    for name, model, b, d in items:
        x, y, yaw = place(b, d)
        body.append(include(name, model, x, y, yaw, f"방향 {b}°, pan 축에서 {d} m"))
        targets.append({"name": name, "model": model, "fire": model == "fire_board", "x": x, "y": y, "yaw": yaw,
                        "bearing_deg": b, "dist_m": d})
    rx, ry, _ = place(140, 2.0)
    px, py, pyaw = place(230, 3.2)
    body += ["", red_cylinder(rx, ry, "방향 140°, 2.0 m"), "", person(px, py, round(pyaw + math.pi / 2, 6), "방향 230°, 3.2 m")]
    write("aim_range", """  aim_range: 정지 상태 조준 시험장 (4·5단계). 로봇은 원점, yaw 0 (base_link +x = 앞). 터렛 pan 0° = 로봇 후방(−x).
  pan 축 = 로봇 기준 (0.24, 0.08). 판은 pan 축에서 방향·거리로 놓고 앞면(+x)이 pan 축을 보게 yaw를 줌.
  불 판 3개 (판끼리 0.75 m 이상), 헷갈리는 그림 2개(사과, 정지 표지), 빨간 원기둥(소화기 흉내), 사람 모형 1개(인터록 시험용)""",
          "\n".join(body), targets, {"x": 0.0, "y": 0.0, "yaw": 0.0},
          [{"name": "red_cylinder", "x": rx, "y": ry}, {"name": "person_1", "x": px, "y": py}])


def corridor():
    """복도: x −1 ~ 7, 양쪽 벽 y = ±1.6. 로봇 x 0 → 5 m, 돌아서(yaw π) 돌아옴. 돌아올 때 터렛(후방)은 +x 쪽을 봄.
    판은 벽 가까이(y = ±1.25), 앞면이 −x 쪽에서 복도 가운데로 30° 돌아 봄 → 돌아오는 로봇이 판을 지난 뒤 뒤쪽 ±44° 안에서 보임"""
    body = ["    <!-- 복도 양쪽 칸막이 (y = ±1.6, x −1 ~ 7), 끝 벽 (x = 7) -->",
            wall("wall_left", 3.0, 1.6, 8.0, 0.05), wall("wall_right", 3.0, -1.6, 8.0, 0.05),
            wall("wall_end", 7.0, 0.0, 0.05, 3.2), ""]
    items = [("fire_1", "fire_board", 2.0, 1.25, math.radians(-150)),      # 왼쪽 벽, 앞면 (−cos30, −sin30)
             ("fire_2", "fire_board", 3.6, -1.25, math.radians(150)),      # 오른쪽 벽, 1.6 m 이상 떨어짐
             ("stop_1", "confuser_stop", 2.8, 1.25, math.radians(-150))]   # 헷갈리는 그림
    targets = []
    for name, model, x, y, yaw in items:
        body.append(include(name, model, x, y, round(yaw, 6), f"벽 가까이 y {y:+.2f}"))
        targets.append({"name": name, "model": model, "fire": model == "fire_board", "x": x, "y": y, "yaw": round(yaw, 6)})
    body += ["", red_cylinder(4.4, 1.3, "왼쪽 벽 가까이"), "", person(-0.8, 1.0, 0.0, "출발점 뒤 (돌아올 때 터렛 시야 밖). 인터록 시험 때 gz set_pose로 시야 안으로 옮김")]
    write("corridor", """  corridor: 미션 시험 (6·7단계). 로봇은 원점·yaw 0에서 출발 → x 5 m → 삼각대 내려놓기(대기) → 제자리 180° → x 0으로 돌아옴.
  터렛 pan 0° = 로봇 후방 → 돌아올 때 +x 쪽(지나온 판들)을 봄. 판은 양쪽 벽 가까이 (판끼리 0.75 m 이상)""",
          "\n".join(body), targets, {"x": 0.0, "y": 0.0, "yaw": 0.0},
          [{"name": "red_cylinder", "x": 4.4, "y": 1.3}, {"name": "person_1", "x": -0.8, "y": 1.0}],
          # 조명: 판 앞면(−x 쪽)을 비추고 벽 그늘이 벽을 따라(x 방향) 생기게 +x로 비스듬히.
          #   aim_range와 같은 해(−0.4 0.2 −0.9)는 벽 그늘이 판을 덮어 불 그림 V 118, 거의 머리 위(−0.05 0.05 −1)는
          #   세운 판 앞면에 빛이 거의 안 닿아 V 127 → fire_model.yaml HSV 하한(V 150) 밑이라 못 잡음
          #   (Gazebo 카메라는 자동 노출 없음). turret_perception README "그늘"
          light_dir="0.6 0.0 -0.8", ambient=0.6)


if __name__ == "__main__":
    aim_range()
    corridor()
    print("worlds/aim_range.sdf, worlds/corridor.sdf, config/aim_range_targets.yaml, config/corridor_targets.yaml")
