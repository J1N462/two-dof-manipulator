"""fire_detector — 터렛 카메라에서 불 모형 검출

입력  image_topic (sensor_msgs/Image, 기본 /turret/image_raw)
      검출은 원본(왜곡된) 화소에서 하고 결과도 원본 화소로 냄. 어안 왜곡은 aim_solver가 camera_info로 편다
      (turret_perception/intrinsics.py: CameraInfo 또는 yaml → turret_tools 형식)
출력  /turret/fire/detections  vision_msgs/Detection2DArray  이 프레임의 모든 후보 (원본 화소)
      /turret/fire/confirmed   vision_msgs/Detection2DArray  N프레임 확인된 목표 1개 (없으면 빈 배열)
      /turret/fire/proc_ms     std_msgs/Float32  프레임당 처리 시간
      /turret/fire/debug_image sensor_msgs/Image  (구독자가 있을 때만) 노랑 = 후보, 초록 = 확인된 목표, 빨강 = 색·모양으로 걸러짐
검출기: turret_tools/config/fire_model.yaml. model_path의 fire.onnx가 없으면 HSV, 있으면 YOLO(ONNX Runtime)로 자동.
header.stamp = 영상 시각 그대로 (지연 측정용). frame_id_override를 주면 frame_id를 바꿈 (Gazebo 광각 카메라용)
※ 시뮬로만 확인. 실물 미검증.
"""
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float32
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from .detector_core import FireDetectorCore


def to_bgr(m):
    """rgb8 / bgr8 영상 메시지 → BGR numpy (행 끝 여백(step) 고려)"""
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
    return cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if m.encoding == "rgb8" else a


def to_msg_det(d, header, cls_name):
    x1, y1, x2, y2, score, _ = d
    o = Detection2D()
    o.header = header
    o.bbox.center.position.x = (x1 + x2) / 2.0
    o.bbox.center.position.y = (y1 + y2) / 2.0
    o.bbox.size_x = float(x2 - x1)
    o.bbox.size_y = float(y2 - y1)
    h = ObjectHypothesisWithPose()
    h.hypothesis.class_id = cls_name
    h.hypothesis.score = float(score)
    o.results.append(h)
    return o


class FireDetector(Node):
    def __init__(self):
        super().__init__("fire_detector")
        for k, v in {"image_topic": "/turret/image_raw", "turret_tools_dir": "", "force_hsv": False,
                     "max_jump_px": 60.0, "frame_id_override": "", "stats_period_s": 10.0,
                     "hsv_filter.enabled": True, "hsv_filter.min_yellow": 0.08, "hsv_filter.max_red": 0.70,
                     "hsv_filter.aspect_range": [0.5, 1.3], "target_select": "center"}.items():
            self.declare_parameter(k, v)
        P = lambda k: self.get_parameter(k).value  # noqa: E731
        flt = {"enabled": P("hsv_filter.enabled"), "min_yellow": P("hsv_filter.min_yellow"),
               "max_red": P("hsv_filter.max_red"), "aspect_range": tuple(P("hsv_filter.aspect_range"))}
        self.core = FireDetectorCore(P("turret_tools_dir"), P("force_hsv"), P("max_jump_px"), hsv_filter=flt,
                                     select=P("target_select"))
        self.frame_override = P("frame_id_override")
        self.get_logger().info(f"검출기 {self.core.kind} (모델 파일 {self.core.model_path}"
                               f"{' 있음' if self.core.kind == 'onnx' else ' 없음 → HSV'}), "
                               f"확인 {self.core.n_confirm}프레임, 영상 {P('image_topic')}")
        self.pub_all = self.create_publisher(Detection2DArray, "/turret/fire/detections", 10)
        self.pub_conf = self.create_publisher(Detection2DArray, "/turret/fire/confirmed", 10)
        self.pub_ms = self.create_publisher(Float32, "/turret/fire/proc_ms", 10)
        self.pub_dbg = self.create_publisher(Image, "/turret/fire/debug_image", 2)
        self.create_subscription(Image, P("image_topic"), self.on_image, qos_profile_sensor_data)
        self.ms, self.t_stats = [], time.time()
        self.stats_period = P("stats_period_s")

    def on_image(self, m):
        bgr = to_bgr(m)
        dets, target, ms = self.core.process(bgr)
        header = m.header
        if self.frame_override:
            header.frame_id = self.frame_override
        a = Detection2DArray(header=header, detections=[to_msg_det(d, header, "fire") for d in dets])
        self.pub_all.publish(a)
        c = Detection2DArray(header=header)
        if target is not None:
            c.detections.append(to_msg_det(target, header, "fire"))
        self.pub_conf.publish(c)
        self.pub_ms.publish(Float32(data=float(ms)))
        self.ms.append(ms)
        if time.time() - self.t_stats > self.stats_period and self.ms:
            v = np.array(self.ms)
            self.get_logger().info(f"처리 시간 {len(v)}프레임: 평균 {v.mean():.1f} ms, 95% {np.percentile(v, 95):.1f} ms, "
                                   f"최대 {v.max():.1f} ms")
            self.ms, self.t_stats = [], time.time()
        if self.pub_dbg.get_subscription_count() > 0:
            vis = bgr.copy()
            for d in self.core.rejected:                       # 색·모양으로 걸러진 후보 = 빨강
                cv2.rectangle(vis, (int(d[0]), int(d[1])), (int(d[2]), int(d[3])), (0, 0, 255), 2)
            for d in dets:
                cv2.rectangle(vis, (int(d[0]), int(d[1])), (int(d[2]), int(d[3])), (0, 255, 255), 2)
            if target is not None:
                cv2.rectangle(vis, (int(target[0]), int(target[1])), (int(target[2]), int(target[3])), (0, 255, 0), 4)
            cv2.putText(vis, f"{self.core.kind} {ms:.1f} ms  confirm {self.core.filter.count}/{self.core.n_confirm}",
                        (15, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
            out = Image(header=header, height=vis.shape[0], width=vis.shape[1], encoding="bgr8",
                        step=vis.shape[1] * 3, data=vis.tobytes())
            self.pub_dbg.publish(out)


def main():
    rclpy.init()
    n = FireDetector()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
