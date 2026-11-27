"""불 검출 핵심 (ROS 무관, 단위 테스트 대상)

turret_tools common.make_fire_detector 를 그대로 씀: fire_model.yaml 의 model_path(fire.onnx)가 있으면 YOLO(ONNX),
없으면 HSV. 그래서 fire.onnx가 생기면 코드 수정 없이 바뀐다.
확인 필터: common.ConfirmFilter (같은 자리 근처에서 N프레임 연속). N = fire_model.yaml confirm_frames.

HSV 후보 거르기 (HSV일 때만. 학습 전 임시. turret_tools 코드는 그대로 두고 여기서 추가):
  색만 보면 빨강·주황 물체를 다 잡으므로, 상자 안의 '불 색 화소' 구성과 모양으로 한 번 더 거름
  - 노랑 비율(H 20~35) ≥ min_yellow : 불 그림의 노란 속불. 빨간 물체(사과·정지 표지·소화기 등)는 거의 0
  - 빨강 비율(H 0~8)   ≤ max_red
  - 가로/세로 ∈ aspect_range : 세로로 긴 빨간 원기둥·소화기를 뺌
  기준값은 그림 파일(fire.png vs negatives/)에서 잼 → 실제 카메라·조명에서는 다시 맞출 것 (실물 미검증)
"""
import os
import time

import cv2
import numpy as np
from turret_driver.tools_path import find_turret_tools, import_tools_module

def limit_onnx_threads(det, model_path, threads):
    """turret_tools OnnxYolo는 세션 옵션 없이 만들어 모든 CPU 코어를 씀 → 같은 모델로 스레드 수만 제한한 세션을 다시 끼움.
    (Gazebo·다른 노드와 같이 돌 때 불 검출이 초당 5장으로 떨어졌던 문제. turret_tools 코드는 그대로)"""
    import onnxruntime as ort
    so = ort.SessionOptions()
    so.intra_op_num_threads, so.inter_op_num_threads = int(threads), 1
    det.sess = ort.InferenceSession(model_path, so, providers=["CPUExecutionProvider"])
    det.inp = det.sess.get_inputs()[0].name
    return det


DEFAULT_FILTER = {"enabled": True, "min_yellow": 0.08, "max_red": 0.70, "aspect_range": (0.5, 1.3)}


def color_shape_features(hsv, box, ranges):
    """상자 안에서 HSV 범위에 드는 화소의 (노랑 비율, 빨강 비율, 가로/세로)"""
    x1, y1, x2, y2 = (int(round(v)) for v in box[:4])
    crop = hsv[max(0, y1):y2, max(0, x1):x2]
    if crop.size == 0:
        return 0.0, 1.0, 0.0
    m = np.zeros(crop.shape[:2], bool)
    for lo, hi in ranges:
        m |= cv2.inRange(crop, np.array(lo), np.array(hi)) > 0
    if m.sum() == 0:
        return 0.0, 1.0, 0.0
    H = crop[:, :, 0][m]
    return float(((H >= 20) & (H <= 35)).mean()), float((H <= 8).mean()), (x2 - x1) / max(1.0, float(y2 - y1))


def passes(feat, flt):
    y, r, a = feat
    return y >= flt["min_yellow"] and r <= flt["max_red"] and flt["aspect_range"][0] <= a <= flt["aspect_range"][1]


class FireDetectorCore:
    def __init__(self, tools_dir="", force_hsv=False, max_jump_px=60.0, confirm_frames=None, hsv_filter=None,
                 select="largest", model_path=None, onnx_threads=4):
        self.tools_dir = find_turret_tools(tools_dir)
        self.common = import_tools_module(self.tools_dir, "common")
        self.cfg = self.common.load_yaml("fire_model.yaml")
        # model_path: 시험용 덮어쓰기 (평소엔 fire_model.yaml model_path 그대로)
        self.det = self.common.make_fire_detector(self.cfg, force_hsv=force_hsv, model_path=model_path)
        self.kind = self.det.name                         # "hsv" | "onnx"
        self.model_path = os.path.realpath(self.common.path(model_path or self.cfg["model_path"]))
        if self.kind == "onnx" and onnx_threads:
            limit_onnx_threads(self.det, self.model_path, onnx_threads)
        n = int(confirm_frames or self.cfg.get("confirm_frames", 5))
        self.filter = self.common.ConfirmFilter(n=n, max_jump_px=max_jump_px)
        self.n_confirm = n
        self.hsv_filter = dict(DEFAULT_FILTER, **(hsv_filter or {}))
        self.ranges = self.cfg["hsv"]["ranges"]
        self.rejected = []
        self.select = select               # largest | center

    def process(self, bgr):
        """→ (검출 목록 [(x1,y1,x2,y2,score,cls)], 확인된 목표 또는 None, 처리 시간 ms)
        목표: select = largest → 목록의 첫 번째 (HSV: 가장 큰 덩어리, YOLO: 점수가 가장 높은 것)
              select = center  → 화면 가운데에 가장 가까운 후보 (지금 보고 있는 불을 계속 따라가게)
        걸러진 후보는 self.rejected"""
        t0 = time.perf_counter()
        dets = self.det.detect(bgr)
        self.rejected = []
        if self.kind == "hsv" and self.hsv_filter["enabled"] and dets:
            hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
            keep = []
            for d in dets:
                (keep if passes(color_shape_features(hsv, d, self.ranges), self.hsv_filter) else self.rejected).append(d)
            dets = keep
        if dets and self.select == "center":
            h, w = bgr.shape[:2]
            dets = sorted(dets, key=lambda d: ((d[0] + d[2]) / 2 - w / 2) ** 2 + ((d[1] + d[3]) / 2 - h / 2) ** 2)
        best = dets[0] if dets else None
        center = None if best is None else ((best[0] + best[2]) / 2.0, (best[1] + best[3]) / 2.0)
        ok = self.filter.update(center)
        ms = (time.perf_counter() - t0) * 1000.0
        return dets, (best if ok else None), ms
