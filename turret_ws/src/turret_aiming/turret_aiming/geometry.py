"""화면의 불 → 3차원 목표점 (거리 추정 두 가지)

픽셀 → 광선: turret_tools common.undistort_normalized (어안이면 cv2.fisheye) 그대로 써서 turret_tools와 같은 결과.
  광학 프레임(z 앞, x 오른쪽, y 아래)에서 방향 (x, y, 1)
거리 추정
  plane : 판 중심 높이(aim_height_m)를 지나는 수평면과 광선의 교차. 바닥이 평평하고 판 높이를 알 때
  box   : 그림의 알려진 높이(fire_model_height_m)와 상자 높이 → 광축 방향 깊이 (common.distance_from_box, 왜곡을 편 좌표)
"""
import numpy as np


def aim_pixel(box, y_ratio):
    """상자에서 조준할 화소 (가로 가운데, 위에서 y_ratio 지점). fire_model.yaml aim_point_y_ratio"""
    return (box[0] + box[2]) / 2.0, box[1] + (box[3] - box[1]) * y_ratio


def pixel_ray_optical(common, u, v, intr):
    """원본 화소 → 광학 프레임 방향 (x, y, 1) (단위 벡터 아님, z = 1)"""
    x, y = common.undistort_normalized(u, v, intr["K"], intr["dist"], intr.get("model", "pinhole"))
    return np.array([x, y, 1.0])


def target_by_plane(T_base_opt, ray_opt, plane_z):
    """→ (목표점, 카메라에서 광선 길이) 또는 (None, -1) (광선이 평면을 향하지 않을 때)"""
    o = T_base_opt[:3, 3]
    d = T_base_opt[:3, :3] @ (ray_opt / np.linalg.norm(ray_opt))
    if abs(d[2]) < 1e-9:
        return None, -1.0
    t = (plane_z - o[2]) / d[2]
    if t <= 0:
        return None, -1.0
    return o + t * d, float(t)


def target_by_box(common, T_base_opt, ray_opt, box, intr, real_h_m):
    """→ (목표점, 광축 방향 깊이 z)"""
    z = float(common.distance_from_box(box, intr["K"], real_h_m, intr))
    if not np.isfinite(z) or z <= 0:
        return None, -1.0
    p_opt = ray_opt * z                                   # (x z, y z, z)
    return T_base_opt[:3, :3] @ p_opt + T_base_opt[:3, 3], z


def laser_ref_px_urdf(T_opt, T_laser, depth, K):
    """레이저 광선(T_laser의 x축)이 카메라 광축 깊이 depth 평면과 만나는 점의 화소 (왜곡을 편 좌표).
    turret_tools 10_calib_laser.py 가 재는 u = u_inf + a/d, v = v_inf + b/d 모델을 URDF 위치로 계산한 것"""
    Ti = np.linalg.inv(T_opt) @ T_laser
    o, d = Ti[:3, 3], Ti[:3, 0]
    P = o + d * (depth - o[2]) / d[2]
    return K[0, 0] * P[0] / P[2] + K[0, 2], K[1, 1] * P[1] / P[2] + K[1, 2]
