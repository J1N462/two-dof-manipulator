"""불 검출 시험 (ROS 없이):  python3 -m pytest src/turret_perception/test -q
그림: turret_tools/assets/emoji/fire.png (저장소에 없으면 fire_noto.png로 대신), negatives/ (Noto, 저장소에 있음)"""
import glob
import os
import sys

import cv2
import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from turret_driver.tools_path import find_turret_tools  # noqa: E402
from turret_perception.detector_core import FireDetectorCore  # noqa: E402

TOOLS = find_turret_tools()
EMOJI = os.path.join(TOOLS, "assets", "emoji")
FIRE = os.path.join(EMOJI, "fire.png") if os.path.exists(os.path.join(EMOJI, "fire.png")) else os.path.join(EMOJI, "fire_noto.png")


def scene(items, size=(720, 1280)):
    """회색 배경 + 흰 판 위에 그림 붙이기. items: [(png 경로 또는 'red_bar', x, y, 높이 px)]"""
    img = np.full(size + (3,), 140, np.uint8)
    for src, x, y, h in items:
        cv2.rectangle(img, (x - int(h * 0.55), y - int(h * 0.7)), (x + int(h * 0.55), y + int(h * 0.7)), (236, 238, 238), -1)
        if src == "red_bar":
            cv2.rectangle(img, (x - h // 6, y - h // 2), (x + h // 6, y + h // 2), (20, 20, 200), -1)
            continue
        em = cv2.imread(src, cv2.IMREAD_UNCHANGED)
        ys, xs = np.nonzero(em[:, :, 3] > 16)
        em = em[ys.min():ys.max() + 1, xs.min():xs.max() + 1]
        w = int(round(em.shape[1] * h / em.shape[0]))
        em = cv2.resize(em, (w, h), interpolation=cv2.INTER_AREA)
        a = em[:, :, 3:4] / 255.0
        roi = img[y - h // 2:y - h // 2 + h, x - w // 2:x - w // 2 + w]
        roi[:] = (roi * (1 - a) + em[:, :, :3] * a).astype(np.uint8)
    return img


@pytest.fixture
def core():
    return FireDetectorCore(force_hsv=True, confirm_frames=3)


def test_uses_hsv_when_no_model():
    c = FireDetectorCore()
    if not os.path.exists(c.model_path):
        assert c.kind == "hsv"


def test_fire_detected_and_box_fits(core):
    img = scene([(FIRE, 640, 360, 120)])
    dets, _, ms = core.process(img)
    assert len(dets) == 1 and ms < 50
    x1, y1, x2, y2 = dets[0][:4]
    assert abs((y2 - y1) - 120) <= 6 and abs((x1 + x2) / 2 - 640) <= 6


@pytest.mark.parametrize("neg", sorted(glob.glob(os.path.join(EMOJI, "negatives", "*.png"))))
def test_confusers_are_filtered(core, neg):
    dets, _, _ = core.process(scene([(neg, 640, 360, 120)]))
    assert dets == []


def test_red_bar_filtered_but_fire_kept(core):
    dets, _, _ = core.process(scene([("red_bar", 300, 360, 240), (FIRE, 900, 360, 100)]))
    assert len(dets) == 1 and dets[0][0] > 700


def test_confirm_after_n_frames_and_reset_on_jump(core):
    a = scene([(FIRE, 640, 360, 120)])
    b = scene([(FIRE, 200, 300, 120)])
    assert core.process(a)[1] is None and core.process(a)[1] is None
    assert core.process(a)[1] is not None             # 3번째 연속 → 확인
    assert core.process(b)[1] is None                  # 멀리 튐 → 처음부터
    assert core.process(scene([]))[1] is None and core.filter.count == 0


def test_filter_can_be_disabled():
    c = FireDetectorCore(force_hsv=True, hsv_filter={"enabled": False})
    stop = os.path.join(EMOJI, "negatives", "emoji_u1f6d1.png")
    assert len(c.process(scene([(stop, 640, 360, 120)]))[0]) == 1      # 끄면 색만 봄 → 정지 표지도 잡힘


YOLO11N = os.path.join(TOOLS, "models", "yolo11n.onnx")


@pytest.mark.skipif(not os.path.exists(YOLO11N), reason="models/yolo11n.onnx 없음")
def test_switches_to_onnx_when_model_file_exists():
    """model_path에 onnx 파일이 있으면 코드 수정 없이 YOLO(ONNX)로 바뀜 — 공개 yolo11n으로 경로만 확인 (불 모델 아님)"""
    c = FireDetectorCore(model_path="models/yolo11n.onnx", confirm_frames=1)
    assert c.kind == "onnx" and c.det.sess.get_session_options().intra_op_num_threads == 4
    dets, _, ms = c.process(scene([(FIRE, 640, 360, 120)]))
    assert isinstance(dets, list) and ms > 0           # 추론이 돌고 같은 형식으로 나옴
    assert c.rejected == []                             # HSV 거르기는 YOLO에 적용 안 함
