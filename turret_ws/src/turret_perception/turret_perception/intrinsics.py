"""카메라 내부 파라미터 읽기 → turret_tools 형식 dict {K, dist, model, size}
model: pinhole | fisheye (turret_tools common의 함수가 그대로 받는 형식)

출처 3가지
  - sensor_msgs/CameraInfo (distortion_model equidistant/fisheye → fisheye, 그 밖 → pinhole)
  - ROS camera_info yaml (camera_matrix / distortion_model / distortion_coefficients) — turret_tools config/camera_info.yaml
  - turret_tools camera_intrinsics.yaml (K / dist / model / image_size)
"""
import numpy as np
import yaml

FISHEYE_NAMES = ("equidistant", "fisheye", "kannala_brandt")


def from_camera_info_msg(m):
    model = "fisheye" if m.distortion_model.lower() in FISHEYE_NAMES else "pinhole"
    d = np.array(m.d, float)
    if model == "fisheye":
        d = (np.r_[d, np.zeros(4)])[:4]
    elif d.size == 0:
        d = np.zeros(5)
    return {"K": np.array(m.k, float).reshape(3, 3), "dist": d, "model": model, "size": (m.width, m.height)}


def from_yaml(path):
    with open(path, encoding="utf-8") as fh:
        y = yaml.safe_load(fh)
    if "camera_matrix" in y:                                   # ROS camera_info yaml
        model = "fisheye" if str(y.get("distortion_model", "")).lower() in FISHEYE_NAMES else "pinhole"
        d = np.array(y.get("distortion_coefficients", {}).get("data", []), float)
        d = (np.r_[d, np.zeros(4)])[:4] if model == "fisheye" else (d if d.size else np.zeros(5))
        return {"K": np.array(y["camera_matrix"]["data"], float).reshape(3, 3), "dist": d, "model": model,
                "size": (int(y["image_width"]), int(y["image_height"]))}
    return {"K": np.array(y["K"], float), "dist": np.array(y["dist"], float),           # turret_tools 형식
            "model": y.get("model", "pinhole"), "size": tuple(y.get("image_size", (0, 0)))}
