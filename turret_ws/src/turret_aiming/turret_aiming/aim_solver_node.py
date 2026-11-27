"""aim_solver — 확인된 불(화면 상자) → 레이저가 그 점을 지나는 관절 각도

입력  /turret/fire/confirmed  vision_msgs/Detection2DArray (fire_detector)
      /turret/joint_states    sensor_msgs/JointState (turret_driver, 실제 각도) — 영상 시각에 가장 가까운 값을 씀
      /robot_description      std_msgs/String (robot_state_publisher) — 순기구학
      카메라 정보: camera_info_source = "topic"(camera_info_topic) 또는 yaml 경로 (어안이면 equidistant)
출력  /turret/aim  turret_interfaces/AimSolution (확인된 불이 없으면 valid=false)

순서: 상자 → 조준 화소(aim_point_y_ratio) → 왜곡을 펴서 광선 → 거리 추정(plane | box) → 목표점(base_footprint)
     → 레이저 광선이 목표점을 지나는 (pan, tilt) (카메라-레이저 시차는 여기서 들어감)
값: aim_height_m (aiming.yaml), fire_model_height_m·aim_point_y_ratio (turret_tools fire_model.yaml),
    명령 한계 (turret_tools turret.yaml limits)
※ 시뮬로만 확인. 실물 미검증.
"""
import bisect
import math
import os

import numpy as np
import rclpy
import yaml
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import CameraInfo, JointState
from std_msgs.msg import String
from turret_driver.tools_path import find_turret_tools, import_tools_module, load_tools_yaml
from turret_interfaces.msg import AimSolution
from turret_perception.intrinsics import from_camera_info_msg, from_yaml
from vision_msgs.msg import Detection2DArray

from .geometry import aim_pixel, laser_ref_px_urdf, pixel_ray_optical, target_by_box, target_by_plane
from .kinematics import UrdfChain, laser_q, ray_angle_deg, solve_laser

PARAMS = {"camera_info_source": "topic", "camera_info_topic": "/turret/camera_info", "distance_method": "plane",
          "aim_height_m": 0.20, "camera_frame": "turret_camera_optical_frame", "laser_frame": "turret_laser_link",
          "turret_tools_dir": "", "laser_ref_source": "urdf"}


class AimSolver(Node):
    def __init__(self):
        super().__init__("aim_solver")
        for k, v in PARAMS.items():
            self.declare_parameter(k, v)
        P = lambda k: self.get_parameter(k).value  # noqa: E731
        tools = find_turret_tools(P("turret_tools_dir"))
        self.common = import_tools_module(tools, "common")
        fcfg = load_tools_yaml(tools, "fire_model.yaml")
        tcfg = load_tools_yaml(tools, "turret.yaml")
        self.real_h = float(fcfg["fire_model_height_m"])
        self.y_ratio = float(fcfg.get("aim_point_y_ratio", 0.5))
        self.lim = (tcfg["limits"]["pan"], tcfg["limits"]["tilt"])
        self.method = P("distance_method")
        self.aim_h = float(P("aim_height_m"))
        self.cam_frame, self.laser_frame = P("camera_frame"), P("laser_frame")
        # 레이저 기준점: urdf | turret_tools(config/laser_calib.yaml) | laser_calib.yaml 경로 (10_calib_laser.py 결과)
        self.laser_ref = P("laser_ref_source")
        if self.laser_ref == "turret_tools":
            self.laser_ref = os.path.join(tools, "config", "laser_calib.yaml")
        self.laser_calib = None
        if self.laser_ref != "urdf":
            self.laser_calib = load_tools_yaml_path(self.laser_ref)
            if self.laser_calib.get("space", "undistorted_px") != "undistorted_px":
                raise ValueError("laser_calib은 space: undistorted_px 여야 함")
            self.get_logger().info(f"레이저 기준점: {self.laser_ref} (u_inf {self.laser_calib['u_inf']:.1f}, a {self.laser_calib['a']:.1f}, "
                                   f"v_inf {self.laser_calib['v_inf']:.1f}, b {self.laser_calib['b']:.1f})")
        self.chain = None
        self.intr = None
        self.js_t, self.js_q = [], []           # 관절 상태 기록 (시각, (pan, tilt) rad)

        src = P("camera_info_source")
        if src == "turret_tools":                    # 02_calib_camera.py 결과 (camera_info.yaml 우선, 없으면 camera_intrinsics.yaml)
            src = tools_intrinsics_path(tools)
        if src == "topic":
            self.create_subscription(CameraInfo, P("camera_info_topic"), self.on_info, 10)
        else:
            self.intr = from_yaml(src)
            self.get_logger().info(f"카메라 정보 {src}: {self.intr['model']} fx {self.intr['K'][0, 0]:.1f}")
        if self.laser_calib is not None and self.intr is not None and \
                self.laser_calib.get("camera_model", self.intr["model"]) != self.intr["model"]:
            raise ValueError("laser_calib을 만든 카메라 모델과 지금 카메라 모델이 다름 → 10_calib_laser.py 다시")
        self.create_subscription(String, "/robot_description", self.on_desc,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(JointState, "/turret/joint_states", self.on_js, 50)
        self.create_subscription(Detection2DArray, "/turret/fire/confirmed", self.on_det, 10)
        self.pub = self.create_publisher(AimSolution, "/turret/aim", 10)
        self.get_logger().info(f"거리 추정 {self.method}, 판 중심 높이 {self.aim_h} m, 그림 높이 {self.real_h} m, "
                               f"조준점 위에서 {self.y_ratio:.0%}, 카메라 정보 {src}")

    def on_info(self, m):
        if self.intr is None:
            self.intr = from_camera_info_msg(m)
            self.get_logger().info(f"카메라 정보: {self.intr['model']} fx {self.intr['K'][0, 0]:.1f} "
                                   f"cx {self.intr['K'][0, 2]:.1f} cy {self.intr['K'][1, 2]:.1f}")

    def on_desc(self, m):
        self.chain = UrdfChain(m.data)

    def on_js(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.js_t.append(t)
        self.js_q.append((m.position[0], m.position[1]))
        if len(self.js_t) > 500:
            del self.js_t[:100], self.js_q[:100]

    def q_at(self, t):
        if not self.js_t:
            return None
        i = bisect.bisect_left(self.js_t, t)
        cands = [j for j in (i - 1, i) if 0 <= j < len(self.js_t)]
        j = min(cands, key=lambda k: abs(self.js_t[k] - t))
        return self.js_q[j]

    def laser_ref_px(self, T_opt, q_img, depth):
        """거리(광축 깊이) depth에서 레이저 점이 찍힐 화소 (왜곡을 편 좌표).
        urdf: 레이저 광선을 카메라 광학 프레임으로 옮겨 깊이 depth 평면과 교차 → 핀홀 투영 (= 10번 보정이 재는 u_inf + a/d 모델)
        파일: turret_tools laser_calib.yaml 의 u = u_inf + a/d, v = v_inf + b/d"""
        if self.laser_calib is not None:
            return self.common.laser_ref_pixel(depth, self.laser_calib)
        return laser_ref_px_urdf(T_opt, self.chain.fk(self.laser_frame, laser_q(*q_img)), depth, self.intr["K"])

    def servo_terms(self, s, T_opt, q_img, target):
        """비주얼 서보잉 오차: 목표 화소와 레이저 기준 화소를 각도로 바꿔 뺌 (영상 시각 기준)"""
        depth = float((np.linalg.inv(T_opt) @ np.r_[target, 1.0])[2])
        ul, vl = self.laser_ref_px(T_opt, q_img, depth)
        ut, vt = self.common.to_undist_px(s.u, s.v, self.intr)
        K = self.intr["K"]
        pt, tt = self.common.undist_px_to_angles(ut, vt, K)
        pl, tl = self.common.undist_px_to_angles(ul, vl, K)
        s.servo_dpan, s.servo_dtilt = math.radians(pt - pl), math.radians(tt - tl)
        s.servo_err_deg = math.hypot(pt - pl, tt - tl)
        s.img_pan, s.img_tilt = q_img
        s.laser_u, s.laser_v = ul, vl

    def on_det(self, m):
        s = AimSolution(header=m.header)
        s.dist_plane_m = s.dist_box_m = s.error_deg = s.servo_err_deg = -1.0
        s.method = self.method
        if not m.detections:
            s.reason = "확인된 불 없음"
            return self.pub.publish(s)
        if self.chain is None or self.intr is None or not self.js_t:
            s.reason = "준비 안 됨 (robot_description / camera_info / joint_states)"
            return self.pub.publish(s)
        d = m.detections[0]
        cx, cy, w, h = d.bbox.center.position.x, d.bbox.center.position.y, d.bbox.size_x, d.bbox.size_y
        box = (cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2)
        t_img = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        q_img = self.q_at(t_img)
        q_now = self.js_q[-1]
        s.cur_pan, s.cur_tilt = q_now
        s.u, s.v = aim_pixel(box, self.y_ratio)
        T = self.chain.fk(self.cam_frame, laser_q(*q_img))
        ray = pixel_ray_optical(self.common, s.u, s.v, self.intr)
        p_plane, s.dist_plane_m = target_by_plane(T, ray, self.aim_h)
        p_box, s.dist_box_m = target_by_box(self.common, T, ray, box, self.intr, self.real_h)
        target = p_plane if self.method == "plane" else p_box
        if target is None:
            s.reason = f"거리 추정 실패 ({self.method})"
            return self.pub.publish(s)
        s.target.x, s.target.y, s.target.z = (float(v) for v in target)
        self.servo_terms(s, T, q_img, target)
        pan, tilt, miss = solve_laser(self.chain, target, q_now, self.laser_frame)
        s.pan, s.tilt = pan, tilt
        s.error_deg = ray_angle_deg(self.chain, laser_q(*q_now), target, self.laser_frame)
        pd, td = math.degrees(pan), math.degrees(tilt)
        if miss > 1e-4:
            s.reason = f"역기구학 실패 (남은 거리 {miss * 1000:.1f} mm)"
            self.get_logger().warn(f"{s.reason}: 시작 {q_now}, 목표 {target.round(3)}", throttle_duration_sec=2.0)
        elif not (self.lim[0][0] <= pd <= self.lim[0][1] and self.lim[1][0] <= td <= self.lim[1][1]):
            s.reason = f"조준 범위 밖 (pan {pd:+.1f}°, tilt {td:+.1f}°)"
        else:
            s.valid = True
        self.pub.publish(s)


def main():
    rclpy.init()
    n = AimSolver()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()



def load_tools_yaml_path(path):
    with open(path, encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def tools_intrinsics_path(tools):
    for name in ("camera_info.yaml", "camera_intrinsics.yaml"):
        p = os.path.join(tools, "config", name)
        if os.path.exists(p):
            return p
    raise FileNotFoundError("turret_tools/config 에 camera_info.yaml / camera_intrinsics.yaml 없음 → 02_calib_camera.py 먼저")
