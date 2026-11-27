"""laser_truth — (시뮬 전용) 레이저 광선과 판의 교차점 = 참값

판 위치는 turret_bringup/config/<월드>_targets.yaml (월드 SDF와 같은 값).
레이저 광선 = (로봇 자세) × TF base_footprint → turret_laser_link 의 x축. 로봇 자세는
  ground_truth_topic 을 주면 gz 참값 자세(/ground_truth/odom, 월드 좌표 — 움직이는 시험용),
  비우면 TF odom → base_footprint (odom 원점 = 소환 자세 robot_spawn 이라고 가정, 바퀴 odom이라 미끄러지면 틀어짐)
출력  /turret/sim/laser_truth   std_msgs/String (JSON)
        hit: 맞은 판 이름 또는 null, dh_mm/dv_mm: 그 판 중심에서 가로(판의 왼쪽 +)·세로(위 +) 차이,
        nearest: 레이저 방향과 가장 가까운 판, err_deg: 그 판 중심까지의 각도 차, laser_on
      /turret/sim/laser_marker  visualization_msgs/MarkerArray  광선(켜짐 빨강 / 꺼짐 회색)과 맞은 점
"""
import json
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
import yaml
from geometry_msgs.msg import Point
from rclpy.node import Node
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


def quat_to_R(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def boards_in_odom(cfg):
    sp = cfg["robot_spawn"]
    c, s = math.cos(-sp["yaw"]), math.sin(-sp["yaw"])
    b = cfg["board"]
    out = []
    for t in cfg["targets"]:
        dx, dy = t["x"] - sp["x"], t["y"] - sp["y"]
        x, y, yaw = c * dx - s * dy, s * dx + c * dy, t["yaw"] - sp["yaw"]
        n = np.array([math.cos(yaw), math.sin(yaw), 0.0])
        eh = np.array([-math.sin(yaw), math.cos(yaw), 0.0])
        center = np.array([x, y, b["center_z"]]) + n * b["front_x"]
        out.append({**t, "center": center, "n": n, "eh": eh})
    return out


def truth(o, d, boards, half_w, half_h):
    """광선(o, d) → 결과 dict"""
    hit, best_t = None, math.inf
    near, near_ang = None, math.inf
    for b in boards:
        v = b["center"] - o
        ang = math.degrees(math.acos(float(np.clip(d @ v / np.linalg.norm(v), -1, 1))))
        if ang < near_ang:
            near, near_ang = b, ang
        den = d @ b["n"]
        if den >= -1e-9:                                   # 앞면을 향하지 않음
            continue
        t = (b["n"] @ v) / den
        if t <= 0:
            continue
        p = o + t * d
        dh, dv = float(b["eh"] @ (p - b["center"])), float(p[2] - b["center"][2])
        if abs(dh) <= half_w and abs(dv) <= half_h and t < best_t:
            hit, best_t = (b, p, dh, dv), t
    r = {"hit": None, "nearest": near["name"], "nearest_fire": bool(near["fire"]), "err_deg": near_ang}
    if hit:
        b, p, dh, dv = hit
        r.update(hit=b["name"], hit_fire=bool(b["fire"]), dh_mm=dh * 1000, dv_mm=dv * 1000,
                 err_mm=math.hypot(dh, dv) * 1000, point=[float(x) for x in p])
    return r


class LaserTruth(Node):
    def __init__(self):
        super().__init__("laser_truth")
        self.declare_parameter("targets_file", "")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("laser_frame", "turret_laser_link")
        self.declare_parameter("ground_truth_topic", "")
        with open(self.get_parameter("targets_file").value, encoding="utf-8") as fh:
            self.cfg = yaml.safe_load(fh)
        self.gt_topic = self.get_parameter("ground_truth_topic").value
        self.gt = None
        if self.gt_topic:                                        # 월드 좌표 그대로 (소환 자세 보정 없음)
            self.boards = boards_in_odom(dict(self.cfg, robot_spawn={"x": 0.0, "y": 0.0, "yaw": 0.0}))
            from nav_msgs.msg import Odometry
            self.create_subscription(Odometry, self.gt_topic, lambda m: setattr(self, "gt", m), 10)
        else:
            self.boards = boards_in_odom(self.cfg)
        self.odom = self.get_parameter("odom_frame").value
        self.laser = self.get_parameter("laser_frame").value
        self.tfb = Buffer()
        self.tfl = TransformListener(self.tfb, self)
        self.laser_on = False
        self.create_subscription(Bool, "/turret/laser_state", lambda m: setattr(self, "laser_on", m.data), 10)
        self.pub = self.create_publisher(String, "/turret/sim/laser_truth", 10)
        self.pub_mk = self.create_publisher(MarkerArray, "/turret/sim/laser_marker", 10)
        self.create_timer(0.05, self.tick)
        self.get_logger().info(f"판 {len(self.boards)}개 ({self.cfg['world']}), odom 원점 = 소환 자세 {self.cfg['robot_spawn']}")

    def tick(self):
        try:
            if self.gt_topic:
                if self.gt is None:
                    return
                tf = self.tfb.lookup_transform("base_footprint", self.laser, rclpy.time.Time())
                ps = self.gt.pose.pose
                Rb = quat_to_R(ps.orientation)
                tb = np.array([ps.position.x, ps.position.y, ps.position.z])
            else:
                tf = self.tfb.lookup_transform(self.odom, self.laser, rclpy.time.Time())
                Rb, tb = np.eye(3), np.zeros(3)
        except Exception:  # noqa: BLE001
            return
        tr = tf.transform
        o = Rb @ np.array([tr.translation.x, tr.translation.y, tr.translation.z]) + tb
        d = Rb @ quat_to_R(tr.rotation)[:, 0]
        r = truth(o, d, self.boards, self.cfg["board"]["half_w"], self.cfg["board"]["half_h"])
        r["laser_on"] = bool(self.laser_on)
        r["stamp"] = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
        self.pub.publish(String(data=json.dumps(r, ensure_ascii=False)))
        end = np.array(r["point"]) if r["hit"] else o + 6.0 * d
        line = Marker(type=Marker.LINE_LIST, action=Marker.ADD, id=0, ns="laser")
        line.header.frame_id = "world" if self.gt_topic else self.odom
        line.scale.x = 0.006
        line.color.r, line.color.g, line.color.b, line.color.a = (1.0, 0.1, 0.1, 1.0) if self.laser_on else (0.6, 0.6, 0.6, 0.6)
        line.points = [Point(x=float(o[0]), y=float(o[1]), z=float(o[2])), Point(x=float(end[0]), y=float(end[1]), z=float(end[2]))]
        dot = Marker(type=Marker.SPHERE, action=Marker.ADD if r["hit"] else Marker.DELETE, id=1, ns="laser")
        dot.header.frame_id = "world" if self.gt_topic else self.odom
        dot.pose.position = line.points[1]
        dot.scale.x = dot.scale.y = dot.scale.z = 0.03
        dot.color.r, dot.color.a = 1.0, 1.0
        self.pub_mk.publish(MarkerArray(markers=[line, dot]))


def main():
    rclpy.init()
    n = LaserTruth()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
