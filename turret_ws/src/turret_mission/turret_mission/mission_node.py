"""turret_mission — 터렛 쪽 미션 상태머신 (스캔 → 발견 확인 → 정지 요청 → 안정 → 조준 → 안전 확인 → 조사 → 확인 → 재출발 허용)

내비게이션(미션) 쪽과의 연결 (nav_interface.mode = action | topic | both, 기본 both)
  미션 → 터렛  /turret/scan_enable (Bool)      true일 때만 스캔 (복귀 구간)
              /turret/robot_stopped (Bool)    토픽 모드: 정지 요청을 받고 멈췄음
              /turret/engage_fire (액션)       액션 모드: 멈춘 뒤 호출. 결과 = 끝, 재출발해도 됨
  터렛 → 미션  /turret/stop_request (Bool)     불 발견, 멈춰 달라 (끝나면 false)
              /turret/resume_allowed (Bool)   토픽 모드: 재출발해도 됨 (1 s 동안 true)
              /turret/mission_state (MissionState)
  정지 확인은 위 둘 중 하나, 또는 /odom 속도가 robot_stopped_speed 아래로 robot_stopped_hold_s 동안 (예비)
안전: 레이저는 이 노드가 켜지 않는다. SAFETY_CHECK에서 /turret/fire_request(Bool)를 안전 노드에 내고,
      안전 노드가 모든 조건을 확인한 뒤 /turret/laser_request로 드라이버에 켬. fire_enabled=false면 조사하지 않음
기록: turret_ws/results/mission_<tag>.csv (출동 한 번 = 한 줄)
※ 시뮬로만 확인. 실물 미검증.
"""
import csv
import json
import math
import os
import threading
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool, String
from turret_driver.tools_path import find_turret_tools
from turret_interfaces.action import EngageFire
from turret_interfaces.msg import AimSolution, MissionState, SafetyStatus, TurretCommand, TurretStatus

from . import core as C

PARAMS = {
    "nav_interface.mode": "both", "odom_topic": "/odom", "robot_stopped_speed": 0.02, "robot_stopped_hold_s": 0.3,
    "scan.pan_deg": 40.0, "scan.rate_deg_s": 30.0, "scan.tilt_deg": 10.0,
    "stop.latency_s": 0.3, "stop.decel": 0.5, "stop.max_pan_deg": 38.0, "stop.min_dist": 1.5, "stop.max_dist": 3.5,
    "stop.wait_timeout_s": 10.0, "lost_timeout_s": 1.0,
    "settle.px": 3.0, "settle.frames": 5, "settle.min_s": 0.3, "settle.timeout_s": 3.0,
    "reacquire.timeout_s": 4.0, "aim.method": "oneshot", "aim.timeout_s": 6.0,
    "servo.gain": 0.6, "servo.max_step_deg": 5.0, "servo.tol_deg": 0.3, "servo.hold_frames": 5,
    "fire_enabled": False, "fire.duration_s": 1.0, "safety_timeout_s": 2.0, "verify.max_error_deg": 1.0,
    "memory_radius_m": 0.6, "results_tag": "", "results_dir": "", "pan_axis": [0.24, 0.08], "mount_yaw": math.pi,
}


class TurretMission(Node):
    def __init__(self):
        super().__init__("turret_mission")
        for k, v in PARAMS.items():
            self.declare_parameter(k, v)
        self.P = lambda k: self.get_parameter(k).value  # noqa: E731
        self.m = C.Machine(C.IDLE)
        self.mem = C.TargetMemory(self.P("memory_radius_m"))
        self.lock = threading.RLock()
        self.cb = ReentrantCallbackGroup()
        self.aim = None                     # 최근 AimSolution (확인된 불이 있을 때만)
        self.aim_t = 0.0                    # 그 수신 시각 (벽시계)
        self.status = None
        self.odom = None
        self.scan_enable = False
        self.robot_stopped_msg = False
        self.laser_on = False
        self.truth = None
        self.cmd = (0.0, math.radians(self.P("scan.tilt_deg")))
        self.scan_dir = 1.0
        self.slow_since = None
        self.target_xy = None
        self.rec = None
        self.rows = []
        self.t_state = time.time()
        self.action_goal = False
        self.last_result = None
        self.resume_until = 0.0

        self.create_subscription(AimSolution, "/turret/aim", self.on_aim, 10)
        self.create_subscription(TurretStatus, "/turret/status", lambda m: setattr(self, "status", m), 10)
        self.create_subscription(Odometry, self.P("odom_topic"), lambda m: setattr(self, "odom", m), 10)
        self.create_subscription(Bool, "/turret/scan_enable", lambda m: setattr(self, "scan_enable", m.data), 10)
        self.create_subscription(Bool, "/turret/robot_stopped", lambda m: setattr(self, "robot_stopped_msg", m.data), 10)
        self.create_subscription(Bool, "/turret/laser_state", lambda m: setattr(self, "laser_on", m.data), 10)
        self.safety = None
        self.create_subscription(SafetyStatus, "/turret/safety/status", lambda m: setattr(self, "safety", m), 10)
        self.create_subscription(String, "/turret/sim/laser_truth", lambda m: setattr(self, "truth", json.loads(m.data)), 10)
        self.pub_cmd = self.create_publisher(TurretCommand, "/turret/cmd_angles", 10)
        self.pub_stop = self.create_publisher(Bool, "/turret/stop_request", 10)
        self.pub_resume = self.create_publisher(Bool, "/turret/resume_allowed", 10)
        self.pub_fire = self.create_publisher(Bool, "/turret/fire_request", 10)
        self.pub_state = self.create_publisher(MissionState, "/turret/mission_state", 10)
        mode = self.P("nav_interface.mode")
        if mode in ("action", "both"):
            ActionServer(self, EngageFire, "/turret/engage_fire", execute_callback=self.on_engage,
                         goal_callback=lambda g: GoalResponse.ACCEPT, cancel_callback=lambda g: CancelResponse.ACCEPT,
                         callback_group=self.cb)
        self.create_timer(0.05, self.tick)
        self.get_logger().info(f"미션 상태머신 시작: nav_interface {mode}, 조준 {self.P('aim.method')}, "
                               f"조사 {'허용' if self.P('fire_enabled') else '안 함 (fire_enabled=false)'}")

    # ── 도구
    def go(self, new, reason=""):
        with self.lock:
            old = self.m.state
            self.m.go(new, reason)
            self.t_state = time.time()
            self.get_logger().info(f"{old} → {new}" + (f" ({reason})" if reason else ""))
            if self.rec is not None:
                self.rec.setdefault("path", []).append(new)
                self.rec[f"t_{new.lower()}"] = round(time.time() - self.rec["t0"], 3)

    def in_state(self):
        return time.time() - self.t_state

    def pose(self):
        if self.odom is None:
            return None, 0.0
        p, q = self.odom.pose.pose.position, self.odom.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return (p.x, p.y, yaw), self.odom.twist.twist.linear.x

    def fresh_aim(self, since=None, max_age=0.5):
        a = self.aim
        if a is None or time.time() - self.aim_t > max_age:
            return None
        if since is not None and self.aim_t < since:
            return None
        return a

    def target_in_odom(self, a):
        """조준 해의 목표점(base_footprint) → 자세 토픽(odom_topic) 좌표계의 (x, y)
        로봇 자세는 odom_topic 한 곳에서만 가져옴 (실물: Nav2 위치 추정, 시뮬: /ground_truth/odom).
        바퀴 odom은 제자리 회전·정지에서 yaw가 수십 도 틀어질 수 있어(시뮬에서 확인) 기억한 불 위치가 어긋남"""
        pose, _ = self.pose()
        if pose is None:
            return None
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return pose[0] + c * a.target.x - s * a.target.y, pose[1] + s * a.target.x + c * a.target.y

    def robot_stopped(self):
        mode = self.P("nav_interface.mode")
        if mode in ("topic", "both") and self.robot_stopped_msg:
            return "topic"
        if mode in ("action", "both") and self.action_goal:
            return "action"
        _, v = self.pose()
        if abs(v) < self.P("robot_stopped_speed"):
            self.slow_since = self.slow_since or time.time()
            if time.time() - self.slow_since >= self.P("robot_stopped_hold_s"):
                return "odom"
        else:
            self.slow_since = None
        return None

    def servo_step(self, a):
        g, mx = self.P("servo.gain"), math.radians(self.P("servo.max_step_deg"))
        return (a.img_pan + float(np.clip(g * a.servo_dpan, -mx, mx)), a.img_tilt + float(np.clip(g * a.servo_dtilt, -mx, mx)))

    def arrived(self, q):
        s = self.status
        return s is not None and not s.in_motion and abs(s.target_pan - q[0]) < 2e-3 and abs(s.target_tilt - q[1]) < 2e-3

    # ── 입력
    def on_aim(self, a):
        if a.reason == "확인된 불 없음" or a.dist_plane_m <= 0 and a.dist_box_m <= 0:
            return
        self.aim, self.aim_t = a, time.time()
        if self.rec is not None and self.m.state in (C.SETTLE, C.AIM, C.SAFETY_CHECK, C.FIRE):
            self.rec.setdefault("_px", []).append((a.u, a.v, time.time()))

    def on_engage(self, goal_handle):
        """액션: 로봇이 멈춘 뒤 호출 → 출동이 끝나면 결과"""
        self.get_logger().info("액션 /turret/engage_fire 받음")
        t0 = time.time()
        self.action_goal = True
        timeout = goal_handle.request.timeout_s or 30.0
        with self.lock:
            if self.m.state in (C.IDLE, C.SCAN):                       # 멈추라고 한 적 없는데 부름 → 지금 보이는 불이 있으면 출동
                if self.fresh_aim() is not None:
                    self.start_record(self.fresh_aim(), "액션으로 시작")
                    self.go(C.STOP_REQUESTED, "액션으로 시작")
        res = EngageFire.Result()
        if self.rec is None and self.m.state not in (C.STOP_REQUESTED, C.TRACK):
            self.action_goal = False
            res.success, res.reason, res.duration_s, res.aim_error_deg = False, "목표 없음", 0.0, -1.0
            goal_handle.abort()
            return res
        self.last_result = None
        fb = EngageFire.Feedback()
        while rclpy.ok() and self.last_result is None and time.time() - t0 < timeout:
            fb.state, fb.elapsed_s = self.m.state, time.time() - t0
            goal_handle.publish_feedback(fb)
            time.sleep(0.1)
        self.action_goal = False
        r = self.last_result or {"result": "실패", "reason": "시간 초과"}
        res.success = r["result"] == "성공"
        res.reason, res.duration_s = r.get("reason", ""), time.time() - t0
        res.aim_error_deg = float(r.get("aim_error_deg", -1.0))
        goal_handle.succeed()
        return res

    # ── 기록
    def start_record(self, a, why):
        self.target_xy = self.target_in_odom(a)
        pose, v = self.pose()
        self.rec = {"t0": time.time(), "start": why, "target_x": None if self.target_xy is None else round(self.target_xy[0], 3),
                    "target_y": None if self.target_xy is None else round(self.target_xy[1], 3),
                    "robot_x_confirm": None if pose is None else round(pose[0], 3), "v_confirm": round(v, 3)}

    def finish(self, result, reason):
        r = self.rec or {"t0": time.time()}
        r.update(result=result, reason=reason, total_s=round(time.time() - r["t0"], 3))
        if self.target_xy is not None:
            self.mem.add(self.target_xy, result)
        px = r.pop("_px", None)
        r["path"] = ">".join(r.get("path", []))
        r.pop("t0", None)
        self.rows.append(r)
        self.last_result = r
        self.save()
        self.get_logger().info(f"출동 끝: {result} ({reason}) " + json.dumps({k: v for k, v in r.items() if k != 'path'},
                                                                          ensure_ascii=False))
        self.rec, self.target_xy = None, None
        _ = px

    def save(self):
        tag = self.P("results_tag")
        if not tag:
            return
        d = self.P("results_dir") or os.path.join(os.path.dirname(find_turret_tools()), "turret_ws", "results")
        os.makedirs(d, exist_ok=True)
        keys = []
        for r in self.rows:
            keys += [k for k in r if k not in keys]
        with open(os.path.join(d, f"mission_{tag}.csv"), "w", newline="", encoding="utf-8") as fh:
            w = csv.DictWriter(fh, fieldnames=keys)
            w.writeheader()
            w.writerows(self.rows)

    # ── 주기 처리 (20 Hz)
    def tick(self):
        with self.lock:
            try:
                self.step()
            except C.BadTransition as e:
                self.get_logger().error(str(e))
            m = TurretCommand()
            m.pan, m.tilt = self.cmd
            self.pub_cmd.publish(m)
            busy = self.m.state in (C.STOP_REQUESTED, C.SETTLE, C.REACQUIRE, C.AIM, C.SAFETY_CHECK, C.FIRE, C.VERIFY)
            self.pub_stop.publish(Bool(data=busy))
            self.pub_resume.publish(Bool(data=time.time() < self.resume_until))
            self.pub_fire.publish(Bool(data=self.m.state in (C.SAFETY_CHECK, C.FIRE) and bool(self.P("fire_enabled"))))
            st = MissionState(state=self.m.state, reason=self.m.reason)
            st.header.stamp = self.get_clock().now().to_msg()
            self.pub_state.publish(st)

    def step(self):
        s = self.m.state
        P = self.P
        if s == C.IDLE:
            self.cmd = (0.0, math.radians(P("scan.tilt_deg")))
            if self.scan_enable:
                self.go(C.SCAN, "스캔 시작")
        elif s == C.SCAN:
            if not self.scan_enable:
                return self.go(C.IDLE, "스캔 끔")
            lim, step = math.radians(P("scan.pan_deg")), math.radians(P("scan.rate_deg_s")) * 0.05
            p = self.cmd[0] + self.scan_dir * step
            if abs(p) > lim:
                self.scan_dir *= -1
                p = math.copysign(lim, p)
            self.cmd = (p, math.radians(P("scan.tilt_deg")))
            a = self.fresh_aim(max_age=0.2)
            if a is not None:
                xy = self.target_in_odom(a)
                if xy is not None and not self.mem.known(xy):
                    self.start_record(a, "스캔 중 발견")
                    self.go(C.TRACK, "불 확인 (N프레임)")
        elif s == C.TRACK:
            a = self.fresh_aim(max_age=P("lost_timeout_s"))
            if a is None:
                self.rec = None
                return self.go(C.SCAN, "놓침")
            if time.time() - self.aim_t < 0.1:
                self.cmd = self.servo_step(a)                      # 이동 중에는 따라보기만
                xy = self.target_in_odom(a)
                if xy is not None:
                    self.target_xy = xy if self.target_xy is None else tuple(0.7 * np.array(self.target_xy) + 0.3 * np.array(xy))
            pose, v = self.pose()
            if pose is None or self.target_xy is None:
                return
            ok, (pan, dist) = C.stop_decision(pose, v, self.target_xy, P("stop.latency_s"), P("stop.decel"),
                                              P("stop.max_pan_deg"), P("stop.min_dist"), P("stop.max_dist"),
                                              pan_axis=tuple(P("pan_axis")), mount_yaw=P("mount_yaw"))
            if ok:
                pred = C.predicted_stop(pose, v, P("stop.latency_s"), P("stop.decel"))
                self.rec.update(robot_x_stopreq=round(pose[0], 3), v_stopreq=round(v, 3), pred_stop_x=round(pred[0], 3),
                                pred_pan_deg=round(pan, 1), pred_dist_m=round(dist, 2))
                self.go(C.STOP_REQUESTED, f"멈출 자리에서 pan {pan:+.0f}°, {dist:.1f} m")
        elif s == C.STOP_REQUESTED:
            a = self.fresh_aim(max_age=0.3)
            if a is not None and time.time() - self.aim_t < 0.1:
                self.cmd = self.servo_step(a)
            how = self.robot_stopped()
            if how:
                pose, _ = self.pose()
                if pose is not None:
                    self.rec["robot_x_stopped"] = round(pose[0], 3)
                    if self.target_xy is not None:
                        pan, dist = C.aim_window(pose, self.target_xy, tuple(P("pan_axis")), P("mount_yaw"))
                        self.rec.update(stopped_pan_deg=round(pan, 1), stopped_dist_m=round(dist, 2))
                self.rec["stopped_by"] = how
                self.go(C.SETTLE, f"정지 확인 ({how})")
            elif self.in_state() > P("stop.wait_timeout_s"):
                self.go(C.ABORT, "로봇이 멈추지 않음")
        elif s == C.SETTLE:
            a = self.fresh_aim(max_age=0.5)
            if a is None:
                return self.go(C.REACQUIRE, "정지 후 화면에서 놓침")
            px = [p for p in self.rec.get("_px", []) if p[2] >= self.t_state]
            n = int(P("settle.frames"))
            if self.in_state() >= P("settle.min_s") and len(px) >= n:
                last = np.array([(u, v) for u, v, _ in px[-n:]])
                if np.max(np.linalg.norm(last - last.mean(0), axis=1)) <= P("settle.px"):
                    self.rec["settle_s"] = round(self.in_state(), 3)
                    return self.go(C.AIM, "흔들림 가라앉음")
            if self.in_state() > P("settle.timeout_s"):
                self.rec["settle_s"] = round(self.in_state(), 3)
                self.rec["settle_timeout"] = True
                self.go(C.AIM, "안정 대기 시간 초과 → 그대로 조준")
        elif s == C.REACQUIRE:
            self.rec["reacquired"] = True
            pose, _ = self.pose()
            if pose is not None and self.target_xy is not None:
                pan, dist = C.aim_window(pose, self.target_xy, tuple(P("pan_axis")), P("mount_yaw"))
                tilt = math.atan2(0.47 - 0.20, max(dist, 0.3))           # 카메라 높이 → 판 중심 (대략)
                self.cmd = (math.radians(pan), tilt)
            a = self.fresh_aim(since=self.t_state + 0.3)
            if a is not None:
                return self.go(C.AIM, "다시 찾음")
            if self.in_state() > P("reacquire.timeout_s"):
                self.go(C.ABORT, "재탐색 실패")
        elif s == C.AIM:
            self.do_aim()
        elif s == C.SAFETY_CHECK:
            if "aim_truth_err_mm" not in self.rec and self.in_state() > 0.3 and self.truth is not None:
                self.rec.update(aim_truth_hit=self.truth.get("hit"), aim_truth_err_mm=self.truth.get("err_mm"),
                                aim_truth_err_deg=round(self.truth.get("err_deg", -1), 3))   # 시뮬 참값 (조준 직후)
            if not P("fire_enabled"):
                if "aim_truth_err_mm" not in self.rec and self.in_state() < 0.5:
                    return                                              # 참값을 한 번 읽고 끝냄
                self.finish("성공", "조준 완료 (조사 안 함: fire_enabled=false)")
                return self.go(C.RESUME, "조사 생략")
            if self.laser_on:
                self.rec["t_laser_on"] = round(time.time() - self.rec["t0"], 3)
                return self.go(C.FIRE, "안전 확인 → 레이저 ON")
            if self.in_state() > P("safety_timeout_s"):
                failed = ", ".join(self.safety.failed) if self.safety is not None else "안전 노드 없음"
                self.go(C.ABORT, f"안전 조건 불만족: {failed}")
        elif s == C.FIRE:
            if not self.laser_on or self.in_state() >= P("fire.duration_s"):
                self.rec["fire_on_s"] = round(self.in_state(), 3)
                if self.truth is not None:
                    self.rec.update(truth_hit=self.truth.get("hit"), truth_err_mm=self.truth.get("err_mm"))
                self.go(C.VERIFY, "조사 끝")
        elif s == C.VERIFY:
            a = self.fresh_aim(max_age=1.0)
            err = a.error_deg if a is not None else -1.0
            self.rec["aim_error_deg"] = round(err, 3)
            ok = self.rec.get("fire_on_s", 0) >= 0.8 * P("fire.duration_s") and 0 <= err <= P("verify.max_error_deg")
            self.finish("성공" if ok else "실패", "조사 확인" if ok else f"조사 {self.rec.get('fire_on_s')} s, 오차 {err:.2f}°")
            self.go(C.RESUME, "끝")
        elif s == C.ABORT:
            self.finish("포기", self.m.reason)
            self.go(C.RESUME, "포기·보고")
        elif s == C.RESUME:
            if self.in_state() < 0.05:
                self.resume_until = time.time() + 1.0
            self.cmd = (self.cmd[0], math.radians(P("scan.tilt_deg")))
            self.go(C.SCAN if self.scan_enable else C.IDLE, "재출발 허용")

    def do_aim(self):
        P = self.P
        r = self.rec
        if self.in_state() > P("aim.timeout_s"):
            return self.go(C.ABORT, "조준 시간 초과")
        a = self.fresh_aim(since=self.t_state)
        if P("aim.method") == "servo":
            if a is None or a.servo_err_deg < 0:
                return
            st = (a.header.stamp.sec, a.header.stamp.nanosec)
            if r.get("_last") == st:
                return
            r["_last"] = st
            r["_hold"] = r.get("_hold", 0) + 1 if a.servo_err_deg < P("servo.tol_deg") else 0
            if r["_hold"] >= P("servo.hold_frames"):
                r.update(aim_s=round(self.in_state(), 3), aim_error_deg=round(a.error_deg, 3))
                r.pop("_last", None), r.pop("_hold", None)
                return self.go(C.SAFETY_CHECK, "서보잉 수렴")
            self.cmd = self.servo_step(a)
            return
        if "_q" not in r:                                         # one-shot: 새 해 한 번
            if a is None:
                return
            if not a.valid:
                return self.go(C.ABORT, f"조준 해 없음: {a.reason}")
            stamp = a.header.stamp.sec + a.header.stamp.nanosec * 1e-9
            now = self.get_clock().now().nanoseconds * 1e-9
            r.update(_q=(a.pan, a.tilt), lat_capture_to_solution_ms=round((now - stamp) * 1000, 1),
                     _t_cmd=time.time(), sol_pan_deg=round(math.degrees(a.pan), 2), sol_tilt_deg=round(math.degrees(a.tilt), 2),
                     dist_plane_m=round(a.dist_plane_m, 3), dist_box_m=round(a.dist_box_m, 3))
            self.cmd = r["_q"]
        elif self.arrived(r["_q"]):
            r["lat_cmd_to_arrive_s"] = round(time.time() - r.pop("_t_cmd"), 3)
            r["aim_s"] = round(self.in_state(), 3)
            r.pop("_q")
            self.go(C.SAFETY_CHECK, "도착 (피드백)")


def main():
    rclpy.init()
    n = TurretMission()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(n)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.save()
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
