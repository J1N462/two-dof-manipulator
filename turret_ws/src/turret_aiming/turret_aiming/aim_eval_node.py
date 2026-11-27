"""aim_eval — (시뮬) 정지 상태 조준 평가. mode = oneshot(A) | servo(B)

시작 자세: 불 판을 차례로 골라 그 방향 근처(pan ±10°, tilt 2~14°, 무작위) → 안정 0.3 s
A one-shot : 새 영상의 조준 해(/turret/aim) 한 번 → 그 각도로 이동 → 도착(피드백) → 참값 기록
B servo    : 새 영상마다 영상 시각 관절 각 + gain × (목표 − 레이저 기준) 각도 차 (한 번에 max_step_deg 까지)
             → 차이가 tol_deg 안에 hold_frames 프레임 연속이면 '조사 준비 끝' → 참값 기록
             gain·max_step_deg·tol_deg·hold_frames 는 turret_tools turret.yaml servo: 그대로
오버슈트: 시작 → 최종 관절 각 방향으로 최종 값을 넘어간 최대 각도 (/turret/joint_states 50 Hz)
참값: laser_truth (/turret/sim/laser_truth) 와 TF(odom → 카메라)로 계산한 실제 거리
결과: <turret_ws>/results/aim_<tag>.csv 와 요약 출력
  ros2 run turret_aiming aim_eval --ros-args -p trials:=20 -p tag:=oneshot_pinhole_plane -p use_sim_time:=true
"""
import csv
import json
import math
import os
import random
import time

import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
from turret_driver.tools_path import find_turret_tools
from turret_interfaces.msg import AimSolution, TurretCommand, TurretStatus
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from .laser_truth_node import boards_in_odom, quat_to_R


def default_results_dir():
    return os.path.join(os.path.dirname(find_turret_tools()), "turret_ws", "results")


class AimEval(Node):
    def __init__(self):
        super().__init__("aim_eval")
        for k, v in {"trials": 20, "seed": 0, "tag": "oneshot", "results_dir": "", "targets_file": "",
                     "settle_s": 0.3, "success_mm": 30.0, "start_pan_deg": [-35.0, 35.0],
                     "start_tilt_deg": [-5.0, 12.0], "solution_timeout_s": 5.0, "mode": "oneshot",
                     "start_mode": "boards", "servo_timeout_s": 8.0}.items():
            self.declare_parameter(k, v)
        self.P = lambda k: self.get_parameter(k).value  # noqa: E731
        with open(self.P("targets_file"), encoding="utf-8") as fh:
            self.boards = boards_in_odom(yaml.safe_load(fh))
        tools = find_turret_tools()
        with open(os.path.join(tools, "config", "turret.yaml"), encoding="utf-8") as fh:
            self.servo = yaml.safe_load(fh)["servo"]
        self.status = self.aim = self.truth = None
        self.traj = []
        self.create_subscription(JointState, "/turret/joint_states",
                                 lambda m: self.traj.append((m.position[0], m.position[1])), 50)
        self.create_subscription(TurretStatus, "/turret/status", lambda m: setattr(self, "status", m), 10)
        self.create_subscription(AimSolution, "/turret/aim", lambda m: setattr(self, "aim", m), 10)
        self.create_subscription(String, "/turret/sim/laser_truth", lambda m: setattr(self, "truth", json.loads(m.data)), 10)
        self.pub = self.create_publisher(TurretCommand, "/turret/cmd_angles", 10)
        self.tfb = Buffer()
        self.tfl = TransformListener(self.tfb, self)
        self.cmd = (0.0, 0.0)

    # ── 도구
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_for(self, sec, cond=None):
        t0 = time.time()
        while time.time() - t0 < sec:
            m = TurretCommand()
            m.pan, m.tilt = self.cmd
            self.pub.publish(m)
            rclpy.spin_once(self, timeout_sec=0.02)
            if cond is not None and cond():
                return True
        return cond is None

    def arrived(self, q):
        s = self.status
        return (s is not None and not s.in_motion and abs(s.target_pan - q[0]) < 1e-3 and abs(s.target_tilt - q[1]) < 1e-3)

    def move(self, q, timeout=5.0):
        self.cmd = q
        t0 = self.now()
        ok = self.spin_for(timeout, lambda: self.arrived(q))
        return ok, self.now() - t0

    def true_dist(self, target_base):
        """조준 목표에 가장 가까운 판 → (판 이름, 판 중심까지 광선 길이, 광축 깊이) — 카메라 자세는 TF"""
        tf = self.tfb.lookup_transform("odom", "turret_camera_optical_frame", rclpy.time.Time())
        o = np.array([tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z])
        R = quat_to_R(tf.transform.rotation)
        b = min(self.boards, key=lambda b: np.linalg.norm(b["center"] - target_base))
        v = b["center"] - o
        return b["name"], float(np.linalg.norm(v)), float((R.T @ v)[2])

    # ── 시험
    def start_pose(self, i, rng):
        if self.P("start_mode") == "boards":
            fires = [b for b in self.boards if b["fire"]]
            b = fires[i % len(fires)]
            return math.radians(b["bearing_deg"] - 180 + rng.uniform(-10, 10)), math.radians(rng.uniform(2, 14)), b["name"]
        return math.radians(rng.uniform(*self.P("start_pan_deg"))), math.radians(rng.uniform(*self.P("start_tilt_deg"))), ""

    def overshoot_deg(self, q0, q1):
        d = np.array(q1) - np.array(q0)
        n = np.linalg.norm(d)
        if n < 1e-6 or not self.traj:
            return 0.0
        u = d / n
        return max(0.0, max(float((np.array(q) - np.array(q1)) @ u) for q in self.traj) * 180 / math.pi)

    def servo_loop(self):
        """B: → (준비 끝 여부, 반복 횟수, 마지막 aim)"""
        g, mx = float(self.servo["gain"]), math.radians(float(self.servo["max_step_deg"]))
        tol, hold_n = float(self.servo["tol_deg"]), int(self.servo["hold_frames"])
        last, hold, it = None, 0, 0
        t0 = time.time()
        while time.time() - t0 < self.P("servo_timeout_s"):
            self.spin_for(0.02)
            a = self.aim
            if a is None or a.servo_err_deg < 0:
                continue
            st = (a.header.stamp.sec, a.header.stamp.nanosec)
            if st == last:
                continue
            last = st
            hold = hold + 1 if a.servo_err_deg < tol else 0
            if hold >= hold_n:
                return True, it, a
            dp, dt = np.clip(g * a.servo_dpan, -mx, mx), np.clip(g * a.servo_dtilt, -mx, mx)
            self.cmd = (a.img_pan + float(dp), a.img_tilt + float(dt))
            it += 1
        return False, it, self.aim

    def run(self):
        rng = random.Random(self.P("seed"))
        rows = []
        mode = self.P("mode")
        self.spin_for(2.0)
        for i in range(self.P("trials")):
            p0, t0, want = self.start_pose(i, rng)
            self.move((p0, t0))
            self.spin_for(self.P("settle_s"))
            t_ready = self.now()
            ok = self.spin_for(self.P("solution_timeout_s"), lambda: self.aim is not None and self.aim.valid and
                               self.aim.header.stamp.sec + self.aim.header.stamp.nanosec * 1e-9 >= t_ready)
            row = {"trial": i, "mode": mode, "start_board": want, "start_pan_deg": round(math.degrees(p0), 2),
                   "start_tilt_deg": round(math.degrees(t0), 2)}
            if not ok:
                row.update(result="해 없음", reason=self.aim.reason if self.aim else "aim 없음")
                rows.append(row)
                self.get_logger().info(f"[{i}] 해 없음: {row['reason']}")
                continue
            a = self.aim
            t_img = a.header.stamp.sec + a.header.stamp.nanosec * 1e-9
            t_sol = self.now()
            name, true_ray, true_depth = self.true_dist(np.array([a.target.x, a.target.y, a.target.z]))
            q_start = self.traj[-1] if self.traj else (p0, t0)
            self.traj = []
            if mode == "servo":
                arrived, iters, a_last = self.servo_loop()
                t_move = self.now() - t_sol
                row.update(servo_iters=iters, servo_err_deg=round(a_last.servo_err_deg, 3) if a_last else None)
            else:
                arrived, t_move = self.move((a.pan, a.tilt))
            q_end = self.traj[-1] if self.traj else q_start
            over = self.overshoot_deg(q_start, q_end)
            self.spin_for(self.P("settle_s"))
            tr = self.truth or {}
            err_mm = tr.get("err_mm")
            success = bool(arrived) and bool(tr.get("hit_fire")) and err_mm is not None and err_mm <= self.P("success_mm")
            row.update(result="성공" if success else "실패", board=name, true_ray_m=round(true_ray, 4),
                       dist_plane_m=round(a.dist_plane_m, 4), true_depth_m=round(true_depth, 4),
                       dist_box_m=round(a.dist_box_m, 4), sol_pan_deg=round(math.degrees(a.pan), 3),
                       sol_tilt_deg=round(math.degrees(a.tilt), 3), img_to_sol_ms=round((t_sol - t_img) * 1000, 1),
                       move_s=round(t_move, 3), total_s=round(self.now() - t_ready - self.P("settle_s"), 3),
                       arrived=arrived, overshoot_deg=round(over, 3), hit=tr.get("hit"),
                       err_mm=None if err_mm is None else round(err_mm, 1),
                       dh_mm=None if err_mm is None else round(tr["dh_mm"], 1),
                       dv_mm=None if err_mm is None else round(tr["dv_mm"], 1), err_deg=round(tr.get("err_deg", -1), 3))
            rows.append(row)
            self.get_logger().info(f"[{i}] {row['result']} 판 {name} 오차 {row['err_mm']} mm "
                                   f"(가로 {row['dh_mm']}, 세로 {row['dv_mm']}), 걸린 시간 {row['total_s']} s, 오버슈트 {over:.2f}°")
        self.save(rows)

    def save(self, rows):
        out = self.P("results_dir") or default_results_dir()
        os.makedirs(out, exist_ok=True)
        f = os.path.join(out, f"aim_{self.P('tag')}.csv")
        keys = sorted({k for r in rows for k in r}, key=lambda k: list(rows[0]).index(k) if k in rows[0] else 99)
        with open(f, "w", newline="", encoding="utf-8") as fh:
            w = csv.DictWriter(fh, fieldnames=keys)
            w.writeheader()
            w.writerows(rows)
        ok = [r for r in rows if r.get("err_mm") is not None]
        e = np.array([r["err_mm"] for r in ok]) if ok else np.array([np.nan])
        pe = np.array([abs(r["dist_plane_m"] - r["true_ray_m"]) * 1000 for r in ok]) if ok else np.array([np.nan])
        be = np.array([abs(r["dist_box_m"] - r["true_depth_m"]) * 1000 for r in ok]) if ok else np.array([np.nan])
        ts = np.array([r["total_s"] for r in ok]) if ok else np.array([np.nan])
        self.get_logger().info(
            f"요약 {self.P('tag')}: {len(rows)}회, 성공 {sum(r['result'] == '성공' for r in rows)}회 "
            f"(불 판 안 {self.P('success_mm'):.0f} mm 이내) | 판 위 오차 평균 {np.nanmean(e):.1f} / 중앙 {np.nanmedian(e):.1f} / "
            f"최대 {np.nanmax(e):.1f} mm | 거리 오차 평면 {np.nanmean(pe):.0f} mm, 상자 {np.nanmean(be):.0f} mm | "
            f"안정→조사 준비 평균 {np.nanmean(ts):.2f} s | 오버슈트 평균 "
            f"{np.nanmean([r['overshoot_deg'] for r in ok]) if ok else float('nan'):.2f}° | {f}")


def main():
    rclpy.init()
    n = AimEval()
    try:
        n.run()
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
