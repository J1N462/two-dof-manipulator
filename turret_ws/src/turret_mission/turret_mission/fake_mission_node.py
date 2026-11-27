"""fake_mission — (시뮬) 팀 미션·Nav2 대신 쓰는 가짜 미션. cmd_vel로 DiffDrive를 직접 몬다

출발(원점, +x) → distance_m 직진 → 삼각대 내려놓기(tripod_wait_s 대기) → 제자리 180° → 원점으로 복귀(scan_enable=true)
복귀 중 /turret/stop_request=true 를 받으면 감속(decel)해서 멈추고
  mode=action : /turret/engage_fire 액션 호출 → 결과가 오면 재출발
  mode=topic  : /turret/robot_stopped=true → /turret/resume_allowed=true 를 받으면 재출발
가감속 accel·decel, 속도 speed_m_s (TASK.md 가정값: 복귀 0.3 m/s, 감속 0.5 m/s²).
위치는 pose_topic (기본 /ground_truth/odom = Nav2 위치 추정 대신 쓰는 gz 참값. 바퀴 odom은 제자리 회전 뒤 yaw가 17°,
정지·출발을 거듭하며 45°까지 틀어져서 쓸 수 없었음 — 임시 본체 모델의 캐스터 마찰이 낮음)
기록: 정지 요청을 받은 위치, 멈춘 위치, 기다린 시간 → 로그와 /turret/sim/fake_mission_log (String JSON)
"""
import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, String
from turret_interfaces.action import EngageFire


class FakeMission(Node):
    def __init__(self):
        super().__init__("fake_mission")
        for k, v in {"mode": "action", "distance_m": 5.0, "speed_m_s": 0.3, "accel": 0.5, "decel": 0.5,
                     "tripod_wait_s": 2.0, "turn_rate": 0.6, "start_delay_s": 3.0, "engage_timeout_s": 30.0,
                     "pose_topic": "/ground_truth/odom"}.items():
            self.declare_parameter(k, v)
        self.P = lambda k: self.get_parameter(k).value  # noqa: E731
        self.odom = None
        self.stop_req = False
        self.resume = False
        self.create_subscription(Odometry, self.P("pose_topic"), lambda m: setattr(self, "odom", m), 10)
        self.create_subscription(Bool, "/turret/stop_request", lambda m: setattr(self, "stop_req", m.data), 10)
        self.create_subscription(Bool, "/turret/resume_allowed", lambda m: setattr(self, "resume", m.data), 10)
        self.pub_vel = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_scan = self.create_publisher(Bool, "/turret/scan_enable", 10)
        self.pub_stopped = self.create_publisher(Bool, "/turret/robot_stopped", 10)
        self.pub_log = self.create_publisher(String, "/turret/sim/fake_mission_log", 10)
        self.ac = ActionClient(self, EngageFire, "/turret/engage_fire")
        self.phase, self.v, self.t_phase = "WAIT", 0.0, time.time()
        self.scan, self.stopped = False, False
        self.goal_future = self.result_future = None
        self.events = []
        self.t_prev = time.time()
        self.create_timer(0.05, self.tick)
        self.get_logger().info(f"가짜 미션: {self.P('distance_m')} m 왕복, {self.P('speed_m_s')} m/s, 정지 연결 {self.P('mode')}")

    def pose(self):
        p, q = self.odom.pose.pose.position, self.odom.pose.pose.orientation
        return p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def log(self, what, **kw):
        x, y, yaw = self.pose()
        e = {"t": round(time.time() - self.t0, 2), "event": what, "x": round(x, 3), "y": round(y, 3), **kw}
        self.events.append(e)
        self.pub_log.publish(String(data=json.dumps(e, ensure_ascii=False)))
        self.get_logger().info(json.dumps(e, ensure_ascii=False))

    def set_phase(self, p):
        self.phase, self.t_phase = p, time.time()

    def ramp(self, target, dt):
        a = self.P("accel") if abs(target) > abs(self.v) else self.P("decel")
        self.v += max(-a * dt, min(a * dt, target - self.v))

    def tick(self):
        now = time.time()
        dt, self.t_prev = now - self.t_prev, now
        if self.odom is None:
            return
        x, y, yaw = self.pose()
        tw = Twist()
        D, V = self.P("distance_m"), self.P("speed_m_s")
        ph = self.phase
        if ph == "WAIT":
            if now - self.t_phase > self.P("start_delay_s"):
                self.t0 = now
                self.log("출발")
                self.set_phase("OUT")
        elif ph == "OUT":
            remain = D - x
            self.ramp(V if remain > self.v ** 2 / (2 * self.P("decel")) + 0.02 else 0.0, dt)
            tw.linear.x = self.v
            tw.angular.z = -1.5 * y - 1.0 * math.atan2(math.sin(yaw), math.cos(yaw))
            if remain <= 0.01 or (remain < 0.1 and abs(self.v) < 1e-3):
                self.v = 0.0
                self.log("삼각대 내려놓기")
                self.set_phase("TRIPOD")
        elif ph == "TRIPOD":
            if now - self.t_phase > self.P("tripod_wait_s"):
                self.set_phase("TURN")
        elif ph == "TURN":
            err = math.atan2(math.sin(math.pi - yaw), math.cos(math.pi - yaw))
            tw.angular.z = max(-self.P("turn_rate"), min(self.P("turn_rate"), 1.5 * err))
            if abs(err) < 0.01:
                self.log("돌아섬")
                self.scan = True
                self.set_phase("BACK")
        elif ph == "BACK":
            if self.stop_req and not self.stopped:
                self.log("정지 요청 받음", v=round(self.v, 3))
                self.set_phase("BRAKE")
            else:
                remain = x
                self.ramp(V if remain > self.v ** 2 / (2 * self.P("decel")) + 0.02 else 0.0, dt)
                tw.linear.x = self.v
                err_yaw = math.atan2(math.sin(math.pi - yaw), math.cos(math.pi - yaw))
                tw.angular.z = 1.5 * y * (1 if abs(yaw) > 1.57 else -1) + 1.0 * err_yaw
                if remain <= 0.01 or (remain < 0.1 and abs(self.v) < 1e-3):
                    self.v = 0.0
                    self.scan = False
                    self.log("출발점 도착, 끝", n_stops=sum(e["event"] == "멈춤" for e in self.events))
                    self.set_phase("DONE")
        elif ph == "BRAKE":
            self.ramp(0.0, dt)
            tw.linear.x = self.v
            if abs(self.v) < 1e-3:
                self.v = 0.0
                self.stopped = True
                self.log("멈춤")
                self.set_phase("ENGAGE")
                if self.P("mode") == "action":
                    if self.ac.wait_for_server(timeout_sec=1.0):
                        g = EngageFire.Goal()
                        g.timeout_s = float(self.P("engage_timeout_s"))
                        self.goal_future = self.ac.send_goal_async(g)
                    else:
                        self.log("액션 서버 없음 → 재출발")
                        self.set_phase("RESUME")
        elif ph == "ENGAGE":
            if self.P("mode") == "action":
                if self.goal_future is not None and self.goal_future.done() and self.result_future is None:
                    self.result_future = self.goal_future.result().get_result_async()
                if self.result_future is not None and self.result_future.done():
                    r = self.result_future.result().result
                    self.log("액션 결과", success=r.success, reason=r.reason, duration_s=round(r.duration_s, 2))
                    self.goal_future = self.result_future = None
                    self.set_phase("RESUME")
            elif self.resume:
                self.log("재출발 허용 받음")
                self.set_phase("RESUME")
            if now - self.t_phase > self.P("engage_timeout_s"):
                self.log("터렛 응답 없음 → 재출발")
                self.set_phase("RESUME")
        elif ph == "RESUME":
            if not self.stop_req:                       # 터렛이 정지 요청을 내릴 때까지
                self.stopped = False
                self.log("재출발")
                self.set_phase("BACK")
        self.pub_vel.publish(tw)
        self.pub_scan.publish(Bool(data=self.scan))
        self.pub_stopped.publish(Bool(data=self.stopped and self.phase == "ENGAGE"))


def main():
    rclpy.init()
    n = FakeMission()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            n.pub_vel.publish(Twist())
        except Exception:  # noqa: BLE001
            pass
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
