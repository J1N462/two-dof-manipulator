#!/usr/bin/env python3
"""시뮬용 laser_calib.yaml 만들기 — turret_tools 10_calib_laser.py가 실물에서 재는 것을 URDF로 대신

  python3 tools/make_sim_laser_calib.py [--cam pinhole|wideangle]  → config/sim_laser_calib_<cam>.yaml
URDF(robot.urdf.xacro, 터렛 0°)의 레이저 광선이 카메라 광축 깊이 d 평면과 만나는 화소(왜곡을 편 좌표)를 여러 d에서 구해
10_calib_laser.py의 fit_parallax로 u = u_inf + a/d, v = v_inf + b/d 를 맞춤. 형식은 10이 저장하는 것과 같음 (space: undistorted_px)
"""
import argparse
import importlib.util
import os
import subprocess
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WS_SRC = os.path.dirname(HERE)
sys.path[:0] = [os.path.join(WS_SRC, p) for p in ("turret_aiming", "turret_driver", "turret_perception")]
from turret_aiming.geometry import laser_ref_px_urdf  # noqa: E402
from turret_aiming.kinematics import UrdfChain, laser_q  # noqa: E402
from turret_driver.tools_path import find_turret_tools  # noqa: E402
from turret_perception.intrinsics import from_yaml  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--cam", default="pinhole", choices=["pinhole", "wideangle"])
a = ap.parse_args()
xacro = os.path.join(WS_SRC, "turret_description", "urdf", "robot.urdf.xacro")
chain = UrdfChain(subprocess.run(["xacro", xacro, "sim_mode:=mock"], check=True, capture_output=True, text=True).stdout)
if a.cam == "wideangle":
    K, model = from_yaml(os.path.join(HERE, "config", "sim_wideangle_camera_info.yaml"))["K"], "fisheye"
else:
    K, model = np.array([[448.1, 0, 640], [0, 448.1, 360], [0, 0, 1.0]]), "pinhole"   # gz pinhole camera_info (2단계에서 확인)
q = laser_q(0.0, 0.0)
T_opt, T_las = chain.fk("turret_camera_optical_frame", q), chain.fk("turret_laser_link", q)
ds = [0.6, 0.9, 1.3, 1.8, 2.5, 3.5]
pts = [laser_ref_px_urdf(T_opt, T_las, d, K) for d in ds]
tools = find_turret_tools()
spec = importlib.util.spec_from_file_location("calib_laser", os.path.join(tools, "10_calib_laser.py"))
m10 = importlib.util.module_from_spec(spec)
sys.path.insert(0, tools)
spec.loader.exec_module(m10)
cal, rms = m10.fit_parallax(ds, [p[0] for p in pts], [p[1] for p in pts])
data = dict({k: float(v) for k, v in cal.items()}, space="undistorted_px", camera_model=model, rms_px=float(rms),
            points=[[d, float(u), float(v)] for d, (u, v) in zip(ds, pts)], image_size=[1280, 720],
            turret_actual_deg=[0.0, 0.0], source="URDF (시뮬용, tools/make_sim_laser_calib.py)")
out = os.path.join(HERE, "config", f"sim_laser_calib_{a.cam}.yaml")
with open(out, "w", encoding="utf-8") as fh:
    fh.write("# 시뮬용 레이저 기준점 — turret_tools 10_calib_laser.py 형식. URDF 레이저 위치로 계산 (실물은 10으로 잴 것)\n")
    yaml.safe_dump(data, fh, allow_unicode=True, sort_keys=False)
print(out, {k: round(v, 3) for k, v in cal.items()}, "RMS", rms)
