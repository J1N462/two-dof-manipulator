"""turret_tools 보정 파일 연결 시험: 02·09·10이 쓰는 형식 그대로 가짜 파일을 만들어 ROS 쪽이 같은 결과를 내는지
  python3 -m pytest src/turret_aiming/test -q"""
import importlib.util
import os
import random
import sys

import numpy as np
import pytest
import yaml

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from turret_aiming.geometry import laser_ref_px_urdf, pixel_ray_optical  # noqa: E402
from turret_aiming.kinematics import laser_q  # noqa: E402
from turret_driver.calib import TurretCalib  # noqa: E402
from turret_driver.tools_path import find_turret_tools, import_tools_module  # noqa: E402
from turret_perception.intrinsics import from_yaml  # noqa: E402

TOOLS = find_turret_tools()
common = import_tools_module(TOOLS, "common")
sys.path.insert(0, os.path.dirname(__file__))
from test_aiming import CHAIN  # noqa: E402  (시험용 로봇)


def load_tool(name):
    spec = importlib.util.spec_from_file_location(name[:-3], os.path.join(TOOLS, name))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def write_02(tmp, K, dist, size, fisheye):
    """02_calib_camera.py save()와 같은 내용"""
    w, h = size
    yaml.safe_dump({"model": "fisheye" if fisheye else "pinhole", "image_size": [w, h], "K": K.tolist(),
                    "dist": dist.tolist()}, open(tmp / "camera_intrinsics.yaml", "w"))
    dm, dd = ("equidistant", list(dist[:4])) if fisheye else ("plumb_bob", list(dist[:5]))
    yaml.safe_dump({"image_width": w, "image_height": h, "camera_name": "turret_camera",
                    "camera_matrix": {"rows": 3, "cols": 3, "data": K.ravel().tolist()}, "distortion_model": dm,
                    "distortion_coefficients": {"rows": 1, "cols": len(dd), "data": [float(x) for x in dd]}},
                   open(tmp / "camera_info.yaml", "w"))


@pytest.mark.parametrize("fisheye", [False, True])
def test_camera_files_give_same_rays_as_turret_tools(tmp_path, fisheye):
    K = np.array([[612.3, 0, 655.1], [0, 610.8, 349.7], [0, 0, 1.0]])
    dist = np.array([0.03, -0.01, 0.002, -0.0005]) if fisheye else np.array([-0.21, 0.05, 0.001, -0.002, 0.0])
    write_02(tmp_path, K, dist, (1280, 720), fisheye)
    a, b = from_yaml(tmp_path / "camera_info.yaml"), from_yaml(tmp_path / "camera_intrinsics.yaml")
    assert a["model"] == b["model"] == ("fisheye" if fisheye else "pinhole")
    model = a["model"]
    for u, v in ((640, 360), (80, 60), (1200, 690)):
        ra, rb = pixel_ray_optical(common, u, v, a), pixel_ray_optical(common, u, v, b)
        assert np.allclose(ra, rb, atol=1e-9)
        assert common.normalized_to_angles(ra[0], ra[1]) == pytest.approx(
            common.pixel_to_angles(u, v, K, dist, model), abs=1e-9)


def test_laser_calib_model_equals_urdf_reference():
    """10_calib_laser.py의 fit_parallax로 '잰' 값(가짜 측정 = URDF 레이저 위치로 만든 점)이 URDF 계산과 같은 기준점을 줌"""
    m10 = load_tool("10_calib_laser.py")
    K = np.array([[448.1, 0, 640], [0, 448.1, 360], [0, 0, 1.0]])
    q = laser_q(0.0, 0.0)
    T_opt, T_las = CHAIN.fk("turret_camera_optical_frame", q), CHAIN.fk("turret_laser_link", q)
    ds = [0.8, 1.2, 1.8, 2.5, 3.5]
    pts = [laser_ref_px_urdf(T_opt, T_las, d, K) for d in ds]
    cal, rms = m10.fit_parallax(ds, [p[0] for p in pts], [p[1] for p in pts])
    assert rms < 1e-6
    for d in (1.0, 1.5, 3.0, 5.0):
        assert common.laser_ref_pixel(d, cal) == pytest.approx(laser_ref_px_urdf(T_opt, T_las, d, K), abs=1e-6)


def test_turret_calib_same_as_turret_tools(tmp_path):
    data = {"pan": {"scale": 0.97, "offset_deg": 2.0, "backlash_deg": 0.5}, "tilt": {"scale": -1.02, "offset_deg": -1.0}}
    (tmp_path / "config").mkdir()
    yaml.safe_dump(data, open(tmp_path / "config" / "turret_calib.yaml", "w"))
    c = TurretCalib.from_tools(str(tmp_path))
    t = common.Turret(verbose=False)
    t.calib = data
    rng = random.Random(1)
    assert c.present
    for _ in range(100):
        ax, v = rng.choice(["pan", "tilt"]), rng.uniform(-60, 60)
        assert c.actual_to_cmd(ax, v) == pytest.approx(t.actual_to_cmd(ax, v))
        assert c.cmd_to_actual(ax, c.actual_to_cmd(ax, v)) == pytest.approx(v)
    assert not TurretCalib.from_tools(str(tmp_path / "nothing")).present     # 파일 없으면 보정 없음
    assert TurretCalib(None).actual_to_cmd("pan", 12.5) == 12.5
