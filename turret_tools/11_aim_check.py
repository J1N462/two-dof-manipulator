"""
11_aim_check.py — 현장 조준 점검 + 두 조준 방식 비교 실험 (ROS 없이)

필요: config/camera_intrinsics.yaml(02), turret_calib.yaml(09), laser_calib.yaml(10), 불 검출기(모델 또는 HSV)

  python 11_aim_check.py
  python 11_aim_check.py --tag "거리2m_정면"        # 기록에 붙일 메모

화면
  노란 상자 = 불,  초록 + = 조준점,  빨강 ○ = 그 거리에서 레이저가 찍힐 곳(기준점)
  위쪽 숫자 = 조준점까지 남은 각도 (pan 왼쪽+, tilt 아래+), 추정 거리

키
  o  한 번 계산해서 쏘기 방식으로 조준 (one-shot)
  v  비주얼 서보잉으로 조준 (매 프레임 고치기)
  f  레이저 발사 (안전 조건 모두 만족할 때만)
  m  측정: 레이저를 잠깐 켜서 실제 점을 찾고 조준점과의 오차(px, mm)를 기록 → results/aim_log_<장소>.csv
  h  터렛 영점으로     i/j/k/l  1°씩 수동 이동     q  종료

안전 (config/turret.yaml laser_safety)
  - 불이 confirm_frames만큼 연속 확인 + 남은 각도 작음 + 터렛이 수평보다 아래 + 화면에 사람 없음 + 1회 최대 시간
  - 사람 검출 모델이 없으면 --no-person-check를 직접 줘야만 발사 가능 (기본은 막음)
"""
import argparse
import math
import time

import cv2
import numpy as np

import common


class Aimer:
    def __init__(self, args):
        self.a = args
        self.intr = common.load_intrinsics()
        self.lcal = common.load_yaml("laser_calib.yaml")
        if self.intr is None or self.lcal is None:
            raise SystemExit("camera_intrinsics.yaml(02)과 laser_calib.yaml(10)이 필요")
        if common.load_yaml("turret_calib.yaml") is None:
            print("※ turret_calib.yaml(09)이 없어 명령 각도 = 실제 각도로 가정")
        self.K, self.dist, self.model = self.intr["K"], self.intr["dist"], self.intr["model"]
        self.fcfg = common.load_yaml("fire_model.yaml")
        self.tcfg = common.load_yaml("turret.yaml")
        self.det = common.make_fire_detector(self.fcfg)
        self.person = None if args.no_person_check else common.make_person_detector(self.fcfg)
        if self.person is None and not args.no_person_check:
            print("※ 사람 검출 모델 없음 → 레이저 발사 막힘 (인터넷 연결 후 다시 실행하거나 --no-person-check)")
        self.confirm = common.ConfirmFilter(self.fcfg["confirm_frames"])
        self.turret = common.Turret()
        self.pan = self.tilt = 0.0                       # 현재 '실제' 각도 (명령한 값 기준)
        self.turret.move_actual(0, 0)
        self.cap = common.open_camera()
        self.log = common.path("results", f"aim_log_{common.site()['site_name']}.csv")
        self.last = None

    # 한 프레임 분석
    def analyze(self, frame):
        boxes = self.det.detect(frame)
        person = bool(self.person.detect(frame)) if self.person else False
        if not boxes:
            self.confirm.update(None)
            return {"box": None, "person": person}
        box = boxes[0]
        tgt = common.aim_point(box, self.fcfg["aim_point_y_ratio"])
        d = common.distance_from_box(box, self.K, self.fcfg["fire_model_height_m"], self.intr)
        ref_c = common.laser_ref_pixel(d, self.lcal)                 # 레이저 기준점 (보정 좌표계)
        tp = common.pixel_to_angles(*tgt, self.K, self.dist, self.model)
        if self.lcal.get("space") == "undistorted_px":                # 새 형식: 왜곡을 편 픽셀
            rp = common.undist_px_to_angles(*ref_c, self.K)
            ref = common.undist_px_to_raw(*ref_c, self.intr)           # 화면에 그릴 실제 픽셀
        else:                                                         # 예전 형식: 실제 픽셀 그대로
            rp = common.pixel_to_angles(*ref_c, self.K, self.dist, self.model)
            ref = ref_c
        confirmed = self.confirm.update(tgt)
        return {"box": box, "tgt": tgt, "ref": ref, "dist": d, "err": (tp[0] - rp[0], tp[1] - rp[1]),
                "confirmed": confirmed, "person": person}

    def move_by(self, dp, dt, wait=True):
        self.pan += dp
        self.tilt += dt
        self.turret.move_actual(self.pan, self.tilt, wait=wait)

    def one_shot(self):
        t0 = time.time()
        r = self.analyze(common.grab(self.cap))
        if r["box"] is None:
            return print("불이 안 보임")
        self.move_by(*r["err"])
        r2 = self.analyze(common.grab(self.cap))
        self.last = {"method": "one_shot", "time_s": round(time.time() - t0, 2), "iterations": 1,
                     "residual_deg": None if r2["box"] is None else round(math.hypot(*r2["err"]), 3)}
        print("one-shot:", self.last)

    def servo(self):
        s = self.tcfg["servo"]
        t0, hold, it = time.time(), 0, 0
        e = None
        while time.time() - t0 < 10.0:
            frame = common.grab(self.cap)
            if frame is None:
                break
            r = self.analyze(frame)
            self.draw(frame, r, "SERVO")
            cv2.waitKey(1)
            self.turret.heartbeat()
            if r["box"] is None:
                hold = 0
                continue
            e = math.hypot(*r["err"])
            if e < s["tol_deg"]:
                hold += 1
                if hold >= s["hold_frames"]:
                    break
                continue
            hold = 0
            k = s["gain"]
            dp = float(np.clip(k * r["err"][0], -s["max_step_deg"], s["max_step_deg"]))
            dt = float(np.clip(k * r["err"][1], -s["max_step_deg"], s["max_step_deg"]))
            self.move_by(dp, dt, wait=False)
            time.sleep(0.05)
            it += 1
        ok = hold >= s["hold_frames"]
        self.last = {"method": "visual_servo", "time_s": round(time.time() - t0, 2), "iterations": it,
                     "residual_deg": None if e is None else round(e, 3), "converged": ok}
        print("servo:", self.last)

    def can_fire(self, r):
        if r["box"] is None or not r["confirmed"]:
            return False, "fire not confirmed"
        if math.hypot(*r["err"]) > 2 * self.tcfg["servo"]["tol_deg"]:
            return False, "aim error too large"
        if self.person is None and not self.a.no_person_check:
            return False, "no person detector"
        return self.turret.laser_allowed(r["person"])

    def fire(self):
        r = self.analyze(common.grab(self.cap))
        ok, why = self.can_fire(r)
        if not ok:
            return print("발사 안 함:", why)
        self.turret.laser_pulse(self.tcfg["laser_safety"]["max_on_s"], r["person"])
        print("발사 완료")

    def measure(self):
        """레이저 점을 실제로 찾아 조준점과의 오차를 기록"""
        off = common.grab(self.cap)
        r = self.analyze(off)
        ok, why = self.can_fire(r)
        if not ok:
            return print("측정 안 함:", why)
        on = self.turret.laser_pulse(0.3, r["person"], during=lambda: (time.sleep(0.12), common.grab(self.cap))[1])
        spot = common.find_laser_spot(off, on) if on is not None else None
        if spot is None:
            return print("레이저 점을 못 찾음")
        su = common.to_undist_px(spot[0], spot[1], self.intr)        # 오차는 왜곡을 편 화면에서 잼
        tu = common.to_undist_px(r["tgt"][0], r["tgt"][1], self.intr)
        epx = math.dist(su, tu)
        emm = epx * r["dist"] / self.K[0, 0] * 1000
        row = {"time": time.strftime("%H:%M:%S"), "tag": self.a.tag, "dist_est_m": round(r["dist"], 3),
               "err_px": round(epx, 2), "err_mm": round(emm, 1), "spot_u": round(spot[0], 1), "spot_v": round(spot[1], 1),
               "tgt_u": round(r["tgt"][0], 1), "tgt_v": round(r["tgt"][1], 1), **(self.last or {"method": "manual"})}
        common.append_csv(self.log, row)
        print(f"측정: 오차 {epx:.1f} px ≈ {emm:.0f} mm (추정 거리 {r['dist']:.2f} m) → {self.log}")

    def draw(self, frame, r, mode=""):
        vis = frame.copy()
        lines = [f"pan {self.pan:+.1f}  tilt {self.tilt:+.1f} (actual deg)  {mode}"]
        if r["box"] is not None:
            b = r["box"]
            cv2.rectangle(vis, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), (0, 255, 255), 2)
            cv2.drawMarker(vis, tuple(map(int, r["tgt"])), (0, 255, 0), cv2.MARKER_CROSS, 22, 2)
            cv2.circle(vis, tuple(map(int, r["ref"])), 9, (0, 0, 255), 2)
            ok, why = self.can_fire(r)
            lines += [f"dist {r['dist']:.2f} m   err pan {r['err'][0]:+.2f}  tilt {r['err'][1]:+.2f} deg",
                      f"confirmed {r['confirmed']}  person {r['person']}  laser {'READY' if ok else 'blocked: ' + why}"]
        else:
            lines.append("no fire")
        lines.append("o one-shot | v servo | f fire | m measure | h home | ijkl jog | q quit")
        common.put_lines(vis, lines)
        cv2.imshow("aim check", vis)

    def run(self):
        while True:
            frame = common.grab(self.cap, 0)
            if frame is None:
                break
            r = self.analyze(frame)
            self.draw(frame, r)
            self.turret.heartbeat()
            k = cv2.waitKey(1) & 0xFF
            if k == ord("o"):
                self.one_shot()
            elif k == ord("v"):
                self.servo()
            elif k == ord("f"):
                self.fire()
            elif k == ord("m"):
                self.measure()
            elif k == ord("h"):
                self.pan = self.tilt = 0.0
                self.turret.move_actual(0, 0)
            elif k in (ord("i"), ord("k"), ord("j"), ord("l")):
                self.move_by({"j": -1, "l": 1}.get(chr(k), 0), {"i": -1, "k": 1}.get(chr(k), 0))
            elif k in (27, ord("q")):
                break
        self.turret.laser_off()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", default="")
    ap.add_argument("--no-person-check", action="store_true", help="사람 검출 없이 발사 허용 (주변에 사람 없을 때만)")
    Aimer(ap.parse_args()).run()
