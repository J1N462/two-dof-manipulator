"""turret_safety — 레이저 인터록. /turret/laser_request 는 이 노드만 낸다 (turret_driver가 발행자 이름을 확인)

입력  /turret/fire_request (Bool, turret_mission)   /turret/arm_switch (Bool, 실물 아밍 스위치)
      /turret/fire/confirmed (확인된 목표)          /turret/aim (조준 오차)
      /turret/joint_states (tilt·pan)               /turret/persons (사람 검출)
      /turret/estop (Bool)                          /turret/status (드라이버 연결)
출력  /turret/laser_request (Bool, 20 Hz — 드라이버는 0.2 s 안에 다시 와야 유지)
      /turret/safety/status (SafetyStatus: 깨진 조건 목록)
조건은 core.py. 값: config/safety.yaml + turret_tools turret.yaml laser_safety·keepout
※ 시뮬로만 확인. 실물 레이저를 켜기 전에 docs/SAFETY.md 의 하드웨어 쪽 요구를 확인할 것
"""
import math
import signal

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from turret_driver.tools_path import find_turret_tools, import_tools_module, load_tools_yaml
from turret_interfaces.msg import AimSolution, SafetyStatus, TurretStatus
from vision_msgs.msg import Detection2DArray

from .core import Inputs, LaserSafety


class SafetyNode(Node):
    def __init__(self):
        super().__init__("turret_safety")
        for k, v in {"armed": False, "max_aim_error_deg": 1.0, "max_age_s": 0.5, "require_estop_topic": False,
                     "turret_tools_dir": "", "rate_hz": 20.0,
                     "min_person_frames": 2, "still_tol_deg": 0.05}.items():
            self.declare_parameter(k, v)
        P = lambda k: self.get_parameter(k).value  # noqa: E731
        tools = find_turret_tools(P("turret_tools_dir"))
        tcfg = load_tools_yaml(tools, "turret.yaml")
        ls = tcfg["laser_safety"]
        tb = import_tools_module(tools, "turret_backend")
        self.core = LaserSafety(P("max_aim_error_deg"), ls["max_tilt_for_laser_deg"], ls["max_on_s"],
                                ls.get("require_no_person", True), P("max_age_s"), tcfg.get("keepout") or [],
                                tb.in_keepout, P("require_estop_topic"), P("min_person_frames"))
        self.still_tol = float(P("still_tol_deg"))
        self.prev_q = None
        self.i = Inputs(now=0.0)
        now = self.now
        cb = self.create_subscription
        cb(Bool, "/turret/fire_request", lambda m: self.set(fire_request=m.data, fire_request_t=now()), 10)
        cb(Bool, "/turret/arm_switch", lambda m: self.set(arm_switch=m.data, arm_switch_t=now()), 10)
        cb(Bool, "/turret/estop", lambda m: self.set(estop=m.data, estop_t=now()), 10)
        cb(Detection2DArray, "/turret/fire/confirmed", lambda m: m.detections and self.set(target_t=now()), 10)
        cb(AimSolution, "/turret/aim", self.on_aim, 10)
        cb(JointState, "/turret/joint_states", self.on_js, 10)
        cb(Detection2DArray, "/turret/persons", self.on_persons, 10)
        cb(TurretStatus, "/turret/status", lambda m: self.set(driver_connected=m.connected, driver_t=now()), 10)
        self.pub = self.create_publisher(Bool, "/turret/laser_request", 10)
        self.pub_st = self.create_publisher(SafetyStatus, "/turret/safety/status", 10)
        self.on, self.bad_prev = False, None
        self.create_timer(1.0 / P("rate_hz"), self.tick)
        self.get_logger().info(f"레이저 인터록: armed 파라미터 {P('armed')}, 최대 조사 {ls['max_on_s']} s, "
                               f"조준 오차 ≤ {P('max_aim_error_deg')}°, tilt > {ls['max_tilt_for_laser_deg']}°, "
                               f"사람 없어야 {ls.get('require_no_person', True)}, 금지 구역 {len(self.core.keepout)}개")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set(self, **kw):
        for k, v in kw.items():
            setattr(self.i, k, v)

    def on_js(self, m):
        q = (math.degrees(m.position[0]), math.degrees(m.position[1]))
        t = self.now()
        if self.prev_q is None or max(abs(q[0] - self.prev_q[0]), abs(q[1] - self.prev_q[1])) > self.still_tol:
            self.i.still_since = t                    # 움직이는 중 → 멈춘 시각을 계속 미룸
        self.prev_q = q
        self.set(pan_deg=q[0], tilt_deg=q[1], joints_t=t)

    def on_persons(self, m):
        t_img = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.i.person_hist = [x for x in self.i.person_hist if x[0] > t_img - 3.0] + [(t_img, len(m.detections))]
        self.set(persons=len(m.detections), persons_t=self.now())

    def on_aim(self, a):
        if a.reason == "확인된 불 없음":
            return
        self.set(aim_error_deg=a.error_deg, aim_valid=a.valid, aim_t=self.now())

    def tick(self):
        self.i.now = self.now()
        self.i.armed_param = bool(self.get_parameter("armed").value)
        on, bad, on_time = self.core.update(self.i)
        self.on = on
        self.pub.publish(Bool(data=on))
        if self.i.fire_request and bad != self.bad_prev:
            self.get_logger().info("레이저 ON 허가" if on else f"레이저 OFF: {', '.join(bad)}")
        self.bad_prev = bad
        st = SafetyStatus(fire_requested=bool(self.i.fire_request), laser_request=on, failed=bad, on_time_s=float(on_time))
        st.header.stamp = self.get_clock().now().to_msg()
        self.pub_st.publish(st)

    def off(self):
        self.pub.publish(Bool(data=False))


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

    def _stop(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)
    n = SafetyNode()
    try:
        while rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            n.off()
        except Exception:  # noqa: BLE001
            pass
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
