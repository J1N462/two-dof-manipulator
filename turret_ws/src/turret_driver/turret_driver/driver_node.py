"""turret_driver — 터렛 하드웨어 어댑터. 다른 노드는 이 노드만 본다.

입력  /turret/cmd_angles     turret_interfaces/TurretCommand  (pan, tilt rad, 우리 약속)
      /turret/laser_request  std_msgs/Bool  ★ 안전 노드(turret_safety)만 발행. 다른 노드가 발행하면 레이저 OFF
출력  /turret/joint_states   sensor_msgs/JointState  실제 각도 (rad, 우리 약속)
      /turret/status         turret_interfaces/TurretStatus
      /turret/laser_state    std_msgs/Bool  드라이버가 실제로 켠 레이저 상태 (시뮬 표시·기록용)

backend (파라미터)
  mock : 하드웨어 없이. 명령을 MotionModel(지연 + 최대 속도)로 흉내 낸 값을 상태로 돌려줌
  sim  : Gazebo의 ros2_control 위치 컨트롤러로 보냄. 피드백은 /joint_states. 목표를 MotionModel로 다듬어 보냄
         (gz 위치 인터페이스는 명령 값으로 바로 가므로, 모터 속도·지연을 여기서 흉내 냄)
  team : 팀 터렛 인터페이스. turret_tools/config/turret.yaml ros2: (토픽·메시지 형식·단위·부호·영점·관절 이름)를 그대로 읽고
         turret_tools turret_backend.Ros2Backend 와 같은 방식으로 보냄 (JointState | Float64MultiArray | JointTrajectory).
         turret_calib.yaml(09)이 있으면 실제 각 ↔ 명령 각 보정을 앞뒤로 적용. 레이저 Bool, 하트비트 Empty(팀 워치독용).
         ★ 명세가 오기 전의 가정값으로 만든 틀 — 실물 미검증

관절 한계·금지 구역은 turret_tools/config/turret.yaml 의 limits·keepout 을 여기서 한 번 더 적용.
명령이 끊기거나(cmd_timeout_s) 레이저 요청이 끊기면(laser_request_timeout_s) 레이저 OFF.
※ mock·sim으로만 확인. 실물 미검증.
"""
import math
import signal

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, Float64MultiArray
from turret_interfaces.msg import TurretCommand, TurretStatus

from .calib import TurretCalib
from .core import LaserGate, Limits, MotionModel, publishers_allowed
from .tools_path import find_turret_tools, import_tools_module, load_tools_yaml

PARAMS = {
    "backend": "mock",
    "turret_tools_dir": "",
    "rate_hz": 50.0,
    "status_rate_hz": 10.0,
    "cmd_timeout_s": 0.5,
    "laser_request_timeout_s": 0.2,
    "feedback_timeout_s": 0.5,
    "allowed_laser_nodes": ["turret_safety"],
    "joint_names": ["turret_pan_joint", "turret_tilt_joint"],
    "motion.delay_s": 0.05,
    "motion.max_vel_deg_s": 120.0,
    "mock.start_deg": [0.0, 0.0],
    "sim.command_topic": "/turret_position_controller/commands",
    "sim.state_topic": "/joint_states",
    "team.heartbeat_hz": 10.0,
}


class TurretDriver(Node):
    def __init__(self):
        super().__init__("turret_driver")
        for k, v in PARAMS.items():
            self.declare_parameter(k, v)
        P = lambda k: self.get_parameter(k).value  # noqa: E731
        self.backend = P("backend")
        self.joint_names = list(P("joint_names"))
        self.allowed_laser = list(P("allowed_laser_nodes"))

        tools = find_turret_tools(P("turret_tools_dir"))
        tb = import_tools_module(tools, "turret_backend")
        tcfg = load_tools_yaml(tools, "turret.yaml")
        self.limits = Limits(tcfg["limits"]["pan"], tcfg["limits"]["tilt"], tcfg.get("keepout") or [], tb.in_keepout)
        self.tol_deg = float(tcfg.get("settle", {}).get("tol_deg", 0.3))
        self.motion = MotionModel(P("motion.delay_s"), P("motion.max_vel_deg_s"), P("mock.start_deg"), self.limits)
        self.gate = LaserGate(P("cmd_timeout_s"), P("laser_request_timeout_s"), P("feedback_timeout_s"))
        self.get_logger().info(
            f"backend={self.backend}, turret_tools={tools}, 명령 한계 pan {self.limits.pan} tilt {self.limits.tilt} [deg], "
            f"금지 구역 {len(self.limits.keepout)}개, 응답 흉내 지연 {self.motion.delay_s}s 최대 {self.motion.max_vel}°/s")

        # 상태
        self.actual = None                    # (pan, tilt) deg
        self.last_feedback_t = None
        self.last_cmd_t = None
        self.target = None
        self.limited = False
        self.req = False
        self.last_req_t = None
        self.pub_ok, self.pub_bad = True, []
        self.laser_on, self.off_reason = False, "요청 없음"
        self.motion_ready = self.backend == "mock"
        if self.backend == "mock":
            self.actual = tuple(self.motion.pos)

        self.create_subscription(TurretCommand, "/turret/cmd_angles", self.on_cmd, 10)
        self.create_subscription(Bool, "/turret/laser_request", self.on_laser_req, 10)
        self.pub_js = self.create_publisher(JointState, "/turret/joint_states", 10)
        self.pub_status = self.create_publisher(TurretStatus, "/turret/status", 10)
        self.pub_laser = self.create_publisher(Bool, "/turret/laser_state",
                                               QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        if self.backend == "sim":
            self.pub_sim = self.create_publisher(Float64MultiArray, P("sim.command_topic"), 10)
            self.create_subscription(JointState, P("sim.state_topic"), self.on_sim_js, 20)
        elif self.backend == "team":
            self.setup_team(tcfg, tb, tools, P("team.heartbeat_hz"))
        elif self.backend != "mock":
            raise ValueError(f"backend는 mock | sim | team: {self.backend}")

        self.dt = 1.0 / P("rate_hz")
        self.t_prev = None
        self.create_timer(self.dt, self.tick)
        self.create_timer(1.0 / P("status_rate_hz"), self.publish_status)
        self.create_timer(0.5, self.check_laser_publishers)

    # ── 시간 (use_sim_time이면 시뮬 시간)
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ── 입력
    def on_cmd(self, m):
        p, t, limited, zone = self.limits.clamp(math.degrees(m.pan), math.degrees(m.tilt))
        if limited and not self.limited:
            why = f"금지 구역 {zone.get('note', '')}" if zone is not None else "명령 한계"
            self.get_logger().warn(f"명령이 잘림 ({why}): 요청 pan {math.degrees(m.pan):+.1f}° tilt "
                                   f"{math.degrees(m.tilt):+.1f}° → {p:+.1f}° {t:+.1f}°")
        self.limited = limited
        self.target = (p, t)
        self.last_cmd_t = self.now()
        if self.motion_ready:
            self.motion.command(self.last_cmd_t, p, t)

    def on_laser_req(self, m):
        self.req = bool(m.data)
        self.last_req_t = self.now()

    def on_sim_js(self, m):
        pos = dict(zip(m.name, m.position))
        if all(n in pos for n in self.joint_names):
            self.actual = (math.degrees(pos[self.joint_names[0]]), math.degrees(pos[self.joint_names[1]]))
            self.last_feedback_t = self.now()
            if not self.motion_ready:              # 첫 피드백에서 '지금 자세'부터 시작
                self.motion.reset(self.actual)
                self.motion_ready = True
                if self.target is not None:
                    self.motion.command(self.now(), *self.target)

    def check_laser_publishers(self):
        names = [i.node_name for i in self.get_publishers_info_by_topic("/turret/laser_request")]
        ok, bad = publishers_allowed(names, self.allowed_laser)
        if bad != self.pub_bad:
            if bad:
                self.get_logger().error(f"허용 안 된 노드가 /turret/laser_request 발행: {bad} → 레이저 OFF")
            self.pub_bad = bad
        self.pub_ok = ok

    # ── 주기 처리
    def tick(self):
        now = self.now()
        dt = self.dt if self.t_prev is None else max(0.0, now - self.t_prev)
        self.t_prev = now
        if self.motion_ready:
            setpoint = self.motion.step(now, dt)
            if self.backend == "mock":
                self.actual = setpoint
                self.last_feedback_t = now
            elif self.backend == "sim" and self.target is not None:
                self.pub_sim.publish(Float64MultiArray(data=[math.radians(setpoint[0]), math.radians(setpoint[1])]))
        if self.backend == "team" and self.target is not None:
            self.team_send(self.target)            # 팀 쪽 모터가 스스로 움직임 → 흉내 모델 없이 목표를 그대로

        on, reason = self.gate.decide(now, self.req, self.last_req_t, self.last_cmd_t, self.last_feedback_t, self.pub_ok)
        if on != self.laser_on:
            self.get_logger().info("레이저 ON" if on else f"레이저 OFF ({reason})")
        self.laser_on, self.off_reason = on, reason
        self.pub_laser.publish(Bool(data=on))
        if self.backend == "team":
            if self.team_laser is not None:
                self.team_laser.publish(Bool(data=on))
            if self.team_hb is not None and now - self.t_hb >= self.hb_period:
                self.team_hb.publish(Empty())
                self.t_hb = now

        if self.actual is not None:
            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.name = self.joint_names
            js.position = [math.radians(self.actual[0]), math.radians(self.actual[1])]
            self.pub_js.publish(js)

    def publish_status(self):
        now = self.now()
        s = TurretStatus()
        s.header.stamp = self.get_clock().now().to_msg()
        s.backend = self.backend
        s.connected = self.last_feedback_t is not None and now - self.last_feedback_t <= self.gate.feedback_timeout_s
        if self.actual is not None:
            s.pan, s.tilt = math.radians(self.actual[0]), math.radians(self.actual[1])
        if self.target is not None:
            s.target_pan, s.target_tilt = math.radians(self.target[0]), math.radians(self.target[1])
            s.in_motion = self.actual is None or any(abs(self.target[i] - self.actual[i]) > self.tol_deg for i in (0, 1))
        s.limited = self.limited
        s.laser_on = self.laser_on
        s.laser_requested = self.req
        s.laser_off_reason = self.off_reason
        s.cmd_age_s = -1.0 if self.last_cmd_t is None else now - self.last_cmd_t
        self.pub_status.publish(s)

    def laser_off_now(self):
        self.laser_on = False
        self.pub_laser.publish(Bool(data=False))
        if self.backend == "team" and self.team_laser is not None:
            self.team_laser.publish(Bool(data=False))

    # ── team backend
    def setup_team(self, tcfg, tb, tools, hb_hz):
        from sensor_msgs.msg import JointState as JS
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        self.r = tcfg["ros2"]
        self.tb = tb
        self.calib = TurretCalib.from_tools(tools)
        self.team_types = {"sensor_msgs/msg/JointState": JS, "std_msgs/msg/Float64MultiArray": Float64MultiArray,
                           "trajectory_msgs/msg/JointTrajectory": JointTrajectory}
        self.JTP = JointTrajectoryPoint
        ctype = self.r["command"]["type"]
        if ctype not in self.team_types:
            raise ValueError(f"지원하지 않는 명령 메시지 형식: {ctype}")
        self.team_cmd = self.create_publisher(self.team_types[ctype], self.r["command"]["topic"], 10)
        self.team_laser = self.create_publisher(Bool, self.r["laser"]["topic"], 10) if self.r.get("laser") else None
        self.team_hb = self.create_publisher(Empty, self.r["heartbeat"]["topic"], 10) if self.r.get("heartbeat") else None
        self.hb_period, self.t_hb = 1.0 / hb_hz, 0.0
        if self.r.get("state"):
            self.create_subscription(JS, self.r["state"]["topic"], self.on_team_state, 20)
        self.get_logger().info(f"team: 명령 {self.r['command']['topic']} ({ctype}), 상태 {self.r.get('state', {}).get('topic')}, "
                               f"단위 {self.r['unit']}, 부호 {self.r['sign']}, 영점 {self.r['zero_deg']}, "
                               f"터렛 보정 {'있음' if self.calib.present else '없음 (turret_calib.yaml)'} — 가정값, 실물 미검증")

    def team_send(self, target):
        cmd = (self.calib.actual_to_cmd("pan", target[0]), self.calib.actual_to_cmd("tilt", target[1]))
        vals = [float(v) for v in self.tb.to_interface_values(cmd[0], cmd[1], self.r)]
        ctype, names = self.r["command"]["type"], list(self.r["joint_names"])
        if ctype == "sensor_msgs/msg/JointState":
            m = self.team_types[ctype]()
            m.header.stamp = self.get_clock().now().to_msg()
            m.name, m.position = names, vals
        elif ctype == "std_msgs/msg/Float64MultiArray":
            m = Float64MultiArray(data=vals)
        else:
            m = self.team_types[ctype]()
            m.joint_names = names
            p = self.JTP()
            p.positions = vals
            t = float(self.r.get("move_time_s", 0.5))
            p.time_from_start.sec, p.time_from_start.nanosec = int(t), int((t % 1) * 1e9)
            m.points = [p]
        self.team_cmd.publish(m)

    def on_team_state(self, m):
        try:
            vals = [m.position[list(m.name).index(n)] for n in self.r["joint_names"]]
        except ValueError:
            return
        cmd = self.tb.from_interface_values(vals, self.r)
        self.actual = (self.calib.cmd_to_actual("pan", cmd[0]), self.calib.cmd_to_actual("tilt", cmd[1]))
        self.last_feedback_t = self.now()


def main():
    # rclpy 기본 시그널 처리를 끔: Ctrl-C에서 컨텍스트가 먼저 닫히면 마지막 '레이저 OFF'를 못 보내기 때문
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

    # SIGINT·SIGTERM 둘 다 직접 받음 (백그라운드로 띄우면 SIGINT가 '무시'로 물려받아지는 경우가 있고,
    # launch는 SIGINT 다음 SIGTERM을 보냄). 어느 쪽이든 아래 finally에서 레이저 OFF를 먼저 보낸 뒤 끝냄
    def _stop(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)
    node = TurretDriver()
    try:
        # spin() 대신 짧게 끊어 돎: 시뮬 시간(/clock)이 멈추면 타이머가 안 깨어나 Ctrl-C를 못 받기 때문
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.laser_off_now()
            node.get_logger().info("종료: 레이저 OFF 발행")
        except Exception:  # noqa: BLE001  (종료 중 발행 실패는 무시)
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
