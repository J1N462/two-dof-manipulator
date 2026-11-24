"""
09_calib_turret.py — 터렛 각도 보정: 영점, 배율(명령 1°가 실제 몇 °인지), 백래시(방향 바꿀 때 유격)

준비 (02_calib_camera.py 먼저)
  1) 마커 인쇄:  python 09_calib_turret.py --make-marker      → aruco_marker.png (15 cm, 100% 인쇄)
  2) 마커를 로봇 정면 중심선 위, 3 m 이상 떨어진 벽에 카메라 높이로 붙이기
     (중심선에서 옆으로/위아래로 어긋나 있으면 --marker-dx-m, --marker-dy-m 로 알려주기)
  3) 터렛을 연결하고 config/turret.yaml 의 backend 를 ros2(팀 인터페이스) 또는 serial 로
     ★ 하드웨어 규칙: 분해·배선 변경 없이 명령만 보냄. 처음엔 --range를 작게(-10 10) 시작해서 방향부터 확인

실행
  python 09_calib_turret.py --marker-dist-m 3.2
  python 09_calib_turret.py --marker-dist-m 3.2 --axis pan --range -30 30 --step 5
  python 09_calib_turret.py --simulate        # 하드웨어 없이 흐름 시험 (가짜 터렛)

원리
  각도 약속: pan 왼쪽(반시계)+, tilt 아래+ (URDF와 같음)
  카메라가 터렛에 붙어 있어서, 터렛이 왼쪽으로 θ 돌면 고정된 마커는 화면에서 오른쪽으로 θ만큼 이동.
  → 실제 터렛 각도 = 마커의 실제 방향 − 화면에서 본 마커 방향
  여러 명령 각도에서 재서 '실제 = 배율 × 명령 + 영점'을 맞춤. 올라가며/내려가며 둘 다 재서 차이 = 백래시.

결과: config/turret_calib.yaml  → 다른 도구와 ROS 노드가 '실제 각도'로 명령할 때 사용
"""
import argparse
import math
import time

import cv2
import numpy as np

import common

ARUCO = cv2.aruco.DICT_4X4_50


def fit_axis(cmds, actuals):
    """실제 = scale * 명령 + offset (최소제곱). 반환 scale, offset, rms"""
    A = np.vstack([cmds, np.ones(len(cmds))]).T
    (s, o), *_ = np.linalg.lstsq(A, np.asarray(actuals), rcond=None)
    rms = float(np.sqrt(np.mean((A @ [s, o] - actuals) ** 2)))
    return float(s), float(o), rms


def backlash(cmds, actuals, dirs):
    """같은 명령 각도에서 올라가며(+1) 잰 값과 내려가며(-1) 잰 값의 평균 차"""
    up = {c: a for c, a, d in zip(cmds, actuals, dirs) if d > 0}
    dn = {c: a for c, a, d in zip(cmds, actuals, dirs) if d < 0}
    diffs = [up[c] - dn[c] for c in up if c in dn]
    return float(np.mean(np.abs(diffs))) if diffs else 0.0


class MarkerReader:
    def __init__(self, cap, K, dist, marker_id=0, model="pinhole"):
        self.cap, self.K, self.dist, self.id, self.model = cap, K, dist, marker_id, model
        self.det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(ARUCO), cv2.aruco.DetectorParameters())

    def apparent(self, n=7):
        """마커 중심의 화면상 방향 (pan 왼쪽+, tilt 아래+) [deg], n장 중앙값"""
        vals = []
        for _ in range(n):
            f = common.grab(self.cap)
            if f is None:
                continue
            corners, ids, _ = self.det.detectMarkers(cv2.cvtColor(f, cv2.COLOR_BGR2GRAY))
            if ids is None:
                continue
            for c, i in zip(corners, ids.flatten()):
                if i == self.id:
                    u, v = c.reshape(4, 2).mean(0)
                    vals.append(common.pixel_to_angles(u, v, self.K, self.dist, self.model))
        if not vals:
            return None
        v = np.array(vals)
        return float(np.median(v[:, 0])), float(np.median(v[:, 1]))


class FakeTurretWorld:
    """--simulate용: 배율 0.97, 영점 +2.0°, 백래시 0.8°, 잡음 0.05°인 가짜 터렛"""

    def __init__(self, scale=0.97, offset=2.0, bl=0.8, noise=0.05, seed=0):
        self.s, self.o, self.bl, self.noise = scale, offset, bl, noise
        self.rng = np.random.default_rng(seed)
        self.cmd = {"pan": 0.0, "tilt": 0.0}
        self.last_dir = {"pan": 1, "tilt": 1}

    def move(self, axis, cmd):
        d = 1 if cmd >= self.cmd[axis] else -1
        if cmd != self.cmd[axis]:
            self.last_dir[axis] = d
        self.cmd[axis] = cmd

    def apparent(self, axis, bearing):
        actual = self.s * self.cmd[axis] + self.o - self.last_dir[axis] * self.bl / 2
        return bearing - actual + self.rng.normal(0, self.noise)


def sweep_values(lo, hi, step):
    """(명령, 방향, 측정할지). 내려갈 때는 한 칸 위로 넘어갔다가 내려와서, 모든 '내려가며' 측정이 위에서 접근하게"""
    up = [float(c) for c in np.arange(lo, hi + 1e-9, step)]
    return ([(c, +1, True) for c in up] + [(hi + step, +1, False)] +
            [(c, -1, True) for c in reversed(up)])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--make-marker", action="store_true")
    ap.add_argument("--marker-size-mm", type=float, default=150)
    ap.add_argument("--marker-id", type=int, default=0)
    ap.add_argument("--marker-dist-m", type=float, default=3.0, help="터렛 회전축에서 마커까지 앞쪽 거리")
    ap.add_argument("--marker-dx-m", type=float, default=0.0, help="마커가 중심선에서 오른쪽으로 떨어진 거리")
    ap.add_argument("--marker-dy-m", type=float, default=0.0, help="마커가 카메라보다 위에 있는 높이")
    ap.add_argument("--axis", choices=["pan", "tilt", "both"], default="both")
    ap.add_argument("--range", nargs=2, type=float, default=[-25, 25], help="명령 각도 범위 [deg]")
    ap.add_argument("--step", type=float, default=5.0)
    ap.add_argument("--simulate", action="store_true")
    a = ap.parse_args()

    if a.make_marker:
        dpi = 300
        px = int(a.marker_size_mm / 25.4 * dpi)
        m = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(ARUCO), a.marker_id, px)
        m = cv2.copyMakeBorder(m, px // 6, px // 6, px // 6, px // 6, cv2.BORDER_CONSTANT, value=255)
        from PIL import Image
        Image.fromarray(m).save("aruco_marker.png", dpi=(dpi, dpi))
        print(f"저장: aruco_marker.png (검은 정사각형 한 변 {a.marker_size_mm:.0f} mm, 100% 인쇄)")
        return

    bearing = {"pan": math.degrees(math.atan2(-a.marker_dx_m, a.marker_dist_m)),   # 오른쪽에 있으면 pan −
               "tilt": math.degrees(math.atan2(-a.marker_dy_m, a.marker_dist_m))}
    axes = ["pan", "tilt"] if a.axis == "both" else [a.axis]
    if a.simulate:
        world, reader, turret = FakeTurretWorld(), None, None
        print("가짜 터렛으로 시험 (정답: 배율 0.97, 영점 +2.0°, 백래시 0.8°)")
    else:
        intr = common.load_intrinsics()
        if intr is None:
            raise SystemExit("config/camera_intrinsics.yaml 없음 → 02_calib_camera.py 먼저")
        cap = common.open_camera()
        reader = MarkerReader(cap, intr["K"], intr["dist"], a.marker_id, intr["model"])
        turret = common.Turret()
        turret.calib = None                       # 보정 전 '명령 각도' 그대로 사용
        if a.marker_dist_m < 2.5:
            print("※ 마커가 가까우면 카메라가 회전축에서 떨어진 만큼 오차가 커짐 (3 m 이상 권장)")

    result = {"date": time.strftime("%Y-%m-%d %H:%M"),
              "setup": {"marker_dist_m": a.marker_dist_m, "marker_dx_m": a.marker_dx_m, "marker_dy_m": a.marker_dy_m}}
    for axis in axes:
        cmds, acts, dirs = [], [], []
        start = a.range[0] - a.step                 # 시작 전에 한 칸 아래에서 출발 (방향 통일)
        if a.simulate:
            world.move(axis, start)
        else:
            turret.move_cmd(start if axis == "pan" else 0, 0 if axis == "pan" else start)
        for cmd, d, measure in sweep_values(a.range[0], a.range[1], a.step):
            if a.simulate:
                world.move(axis, cmd)
            else:
                turret.move_cmd(cmd if axis == "pan" else 0, cmd if axis == "tilt" else 0)
            if not measure:
                continue
            if a.simulate:
                app = world.apparent(axis, bearing[axis])
            else:
                r = reader.apparent()
                if r is None:
                    print(f"  {axis} {cmd:+.1f}°: 마커 안 보임 (건너뜀)")
                    continue
                app = r[0] if axis == "pan" else r[1]
            actual = bearing[axis] - app
            cmds.append(cmd)
            acts.append(actual)
            dirs.append(d)
            print(f"  {axis} 명령 {cmd:+6.1f}° ({'↑' if d > 0 else '↓'}) → 실제 {actual:+7.2f}°")
        if len(cmds) < 4:
            print(f"{axis}: 측정이 너무 적음")
            continue
        s, o, rms = fit_axis(np.array(cmds), np.array(acts))
        bl = backlash(cmds, acts, dirs)
        result[axis] = {"scale": round(s, 5), "offset_deg": round(o, 4), "backlash_deg": round(bl, 3),
                        "rms_deg": round(rms, 4), "n": len(cmds), "cmd_range": list(a.range)}
        print(f"\n[{axis}] 실제 = {s:.4f} × 명령 {o:+.3f}°   (맞춤 오차 RMS {rms:.3f}°, 백래시 {bl:.2f}°)")
        if s < 0:
            print("  → 배율이 음수: 명령 방향과 실제 방향이 반대 (보정값이 자동으로 뒤집어 줌)")
        if abs(abs(s) - 1) > 0.05:
            print("  ※ 배율이 1에서 5% 이상 벗어남: 서보 각도 범위 설정·기어비 확인")
        if bl > 1.0:
            print("  ※ 백래시 1° 초과: 조준할 때 항상 같은 방향에서 접근하게 하거나 기구 유격 줄이기")
    if not a.simulate:
        turret.move_cmd(0, 0)
    f = common.save_yaml("turret_calib.yaml" if not a.simulate else "turret_calib_simulated.yaml", result)
    print("\n저장:", f)


if __name__ == "__main__":
    main()
