"""
turret_backend.py — 터렛 하드웨어와 실제로 말을 주고받는 부분 (여기만 바꾸면 나머지 도구는 그대로)

backend (config/turret.yaml 의 backend:)
  dryrun : 명령을 화면에만 출력. 하드웨어 없이 흐름 시험
  serial : MCU에 문자열 명령 (예전 방식. 팀이 시리얼을 열어주는 경우)
  ros2   : 팀이 만드는 터렛 ROS 2 인터페이스에 토픽으로 명령  ← 이번 프로젝트의 기본 예정

각도 약속은 이 파일 밖에서는 하나뿐: 도 단위, pan 왼쪽+, tilt 아래+ (URDF와 같음).
팀 인터페이스의 단위(도/라디안)·부호·영점·관절 이름이 다르면 turret.yaml 의 ros2: 항목만 고치면 됨.

★ ros2 backend는 팀 인터페이스 명세가 나오기 전에 만든 '틀'이라 실물 미검증.
  명세가 나오면 메시지 형식이 아래 지원 목록에 있는지 먼저 보고, 없으면 _make_command_msg만 추가.
"""
import threading
import time


def in_keepout(pan_actual_deg, zones):
    """pan 각도가 금지 구역(상판·라이다와 부딪힐 수 있는 방향)에 들어가면 그 구역 dict, 아니면 None.
    구역 경계가 겹치면 tilt 상한이 더 낮은(더 안전한) 쪽을 고름"""
    hit = [z for z in (zones or []) if z["pan_deg"][0] <= pan_actual_deg <= z["pan_deg"][1]]
    return min(hit, key=lambda z: z["max_tilt_deg"]) if hit else None


# ───────────────────────── 단위·부호 변환 (ros2 backend용, 테스트 가능하게 순수 함수) ─────────────────────────
def to_interface_values(pan_deg, tilt_deg, rcfg):
    """우리 약속(도, pan 왼쪽+, tilt 아래+) → 팀 인터페이스 값 [pan, tilt]"""
    import math
    out = []
    for axis, v in (("pan", pan_deg), ("tilt", tilt_deg)):
        v = rcfg["sign"][axis] * v + rcfg["zero_deg"][axis]
        out.append(math.radians(v) if rcfg["unit"] == "rad" else v)
    return out


def from_interface_values(values, rcfg):
    """팀 인터페이스 값 [pan, tilt] → 우리 약속 (도)"""
    import math
    out = []
    for axis, v in zip(("pan", "tilt"), values):
        v = math.degrees(v) if rcfg["unit"] == "rad" else v
        out.append((v - rcfg["zero_deg"][axis]) * rcfg["sign"][axis])   # sign은 ±1이라 역수 = 자기 자신
    return tuple(out)


def angles_close(a, b, tol_deg):
    return a is not None and b is not None and abs(a[0] - b[0]) <= tol_deg and abs(a[1] - b[1]) <= tol_deg


# ───────────────────────── backend들 ─────────────────────────
class _Base:
    has_feedback = False

    def __init__(self, cfg, verbose=True):
        self.cfg, self.verbose = cfg, verbose

    def move(self, pan, tilt):
        raise NotImplementedError

    def laser(self, on):
        raise NotImplementedError

    def heartbeat(self):
        pass

    def read_angles(self):
        """현재 각도 (도, 우리 약속). 피드백이 없으면 None"""
        return None

    def wait_settled(self, pan, tilt, scfg):
        """피드백이 있으면 목표에 도착할 때까지(최대 timeout_s), 없으면 고정 시간 대기"""
        timeout = scfg.get("timeout_s", 1.5)
        tol = scfg.get("tol_deg", 0.3)
        fallback = scfg.get("fallback_s", self.cfg.get("settle_s", 0.4))
        if not self.has_feedback:
            time.sleep(fallback)
            return True
        t0 = time.time()
        while time.time() - t0 < timeout:
            if angles_close(self.read_angles(), (pan, tilt), tol):
                time.sleep(scfg.get("extra_s", 0.1))   # 도착 후 떨림 가라앉기
                return True
            time.sleep(0.02)
        if self.verbose:
            print(f"[경고] {timeout}s 안에 목표에 도착하지 않음 (목표 {pan:+.1f}, {tilt:+.1f}, 현재 {self.read_angles()})")
        return False


class DryRunBackend(_Base):
    def move(self, pan, tilt):
        if self.verbose:
            print(f"[dryrun] move pan {pan:+.2f} tilt {tilt:+.2f} (deg)")

    def laser(self, on):
        if self.verbose and on:
            print("[dryrun] laser ON")

    def heartbeat(self):
        pass


class SerialBackend(_Base):
    def __init__(self, cfg, verbose=True):
        super().__init__(cfg, verbose)
        import serial
        s = cfg["serial"]
        self.s = s
        self.ser = serial.Serial(s["port"], s["baud"], timeout=0.1)
        time.sleep(2.0)                      # 아두이노류는 연결 시 리셋됨

    def _send(self, text):
        self.ser.write(text.encode())

    def move(self, pan, tilt):
        self._send(self.s["move_cmd"].format(pan=pan, tilt=tilt))

    def laser(self, on):
        self._send(self.s["laser_on_cmd"] if on else self.s["laser_off_cmd"])

    def heartbeat(self):
        self._send(self.s["heartbeat_cmd"])


class Ros2Backend(_Base):
    """팀 터렛 인터페이스(ROS 2 토픽)에 연결. rclpy가 있는 환경(로봇 PC, ROS를 source한 셸)에서만 동작.

    지원하는 명령 메시지 (turret.yaml ros2.command.type):
      sensor_msgs/msg/JointState          name + position
      std_msgs/msg/Float64MultiArray      data = [pan, tilt]
      trajectory_msgs/msg/JointTrajectory 점 하나, time_from_start = move_time_s
    상태(피드백): sensor_msgs/msg/JointState (joint_names 순서로 찾음)
    레이저: std_msgs/msg/Bool 토픽 / 하트비트: std_msgs/msg/Empty 토픽 (팀 펌웨어 워치독용)
    """

    def __init__(self, cfg, verbose=True):
        super().__init__(cfg, verbose)
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Bool, Empty, Float64MultiArray
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        self.r = cfg["ros2"]
        self._types = {"sensor_msgs/msg/JointState": JointState, "std_msgs/msg/Float64MultiArray": Float64MultiArray,
                       "trajectory_msgs/msg/JointTrajectory": JointTrajectory}
        self._JTP, self._Bool, self._Empty, self._JointState = JointTrajectoryPoint, Bool, Empty, JointState
        if not rclpy.ok():
            rclpy.init()
        self.node = Node(self.r.get("node_name", "turret_tools"))
        ctype = self.r["command"]["type"]
        if ctype not in self._types:
            raise SystemExit(f"지원하지 않는 명령 메시지 형식: {ctype} → turret_backend.py에 추가 필요")
        self.cmd_pub = self.node.create_publisher(self._types[ctype], self.r["command"]["topic"], 10)
        self.laser_pub = self.node.create_publisher(Bool, self.r["laser"]["topic"], 10) if self.r.get("laser") else None
        self.hb_pub = self.node.create_publisher(Empty, self.r["heartbeat"]["topic"], 10) if self.r.get("heartbeat") else None
        self._fb = None
        self._lock = threading.Lock()
        if self.r.get("state"):
            self.has_feedback = True
            self.node.create_subscription(JointState, self.r["state"]["topic"], self._on_state, 10)
        self._spin = threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True)
        self._spin.start()

    def _on_state(self, msg):
        names = self.r["joint_names"]
        try:
            vals = [msg.position[list(msg.name).index(n)] for n in names]
        except ValueError:
            return
        with self._lock:
            self._fb = from_interface_values(vals, self.r)

    def read_angles(self):
        with self._lock:
            return self._fb

    def move(self, pan, tilt):
        vals = to_interface_values(pan, tilt, self.r)
        ctype = self.r["command"]["type"]
        names = self.r["joint_names"]
        if ctype == "sensor_msgs/msg/JointState":
            m = self._JointState()
            m.header.stamp = self.node.get_clock().now().to_msg()
            m.name, m.position = list(names), [float(v) for v in vals]
        elif ctype == "std_msgs/msg/Float64MultiArray":
            m = self._types[ctype]()
            m.data = [float(v) for v in vals]
        else:
            m = self._types[ctype]()
            m.joint_names = list(names)
            p = self._JTP()
            p.positions = [float(v) for v in vals]
            t = float(self.r.get("move_time_s", 0.5))
            p.time_from_start.sec, p.time_from_start.nanosec = int(t), int((t % 1) * 1e9)
            m.points = [p]
        self.cmd_pub.publish(m)

    def laser(self, on):
        if self.laser_pub is None:
            if on:
                raise SystemExit("turret.yaml ros2.laser 토픽이 없음 → 레이저를 켤 수 없음")
            return
        m = self._Bool()
        m.data = bool(on)
        self.laser_pub.publish(m)

    def heartbeat(self):
        if self.hb_pub is not None:
            self.hb_pub.publish(self._Empty())


def make_backend(cfg, verbose=True):
    name = cfg["backend"]
    if name == "dryrun":
        return DryRunBackend(cfg, verbose)
    if name == "serial":
        return SerialBackend(cfg, verbose)
    if name == "ros2":
        return Ros2Backend(cfg, verbose)
    raise SystemExit(f"turret.yaml backend 값 확인: {name} (dryrun | serial | ros2)")
