"""ArUco マーカーの検出（ROS に依存しない）。

大会のマーカーは DICT_7x7_1000。検出したマーカーは、ローバー基準（base_link）の位置 (x, y, z) と ID にして、
/aruco/detections（PointCloud2、フィールド x, y, z, id）に出す。実機（aruco_detector_node）も
シミュレーター（fake_sensors_node）も同じ形で出すので、使う側（mission_node）は区別しない。

  fake_detections()   シミュレーター用：本当の位置から「カメラに写るマーカー」を選び、誤差を足す
  detect_markers()    実機用：画像から OpenCV（cv2.aruco）で見つけ、カメラ座標の位置を求める
  ids_in_image()      画像に写っている ID だけ（ゴールの画像からゴールのマーカーの ID を読む）
"""

import math
from dataclasses import dataclass

import numpy as np

DICTIONARY = 'DICT_7X7_1000'


@dataclass
class CameraParams:
    hfov_deg: float = 70.0        # 横の画角 [度]
    min_range: float = 0.5        # これより近いと写りきらない [m]
    max_range: float = 10.0       # これより遠いと小さすぎて読めない [m]（マーカーの大きさ・解像度しだい）
    range_sigma: float = 0.03     # 距離の誤差（距離に比例する分）
    range_sigma0: float = 0.05    # 距離の誤差（一定の分）[m]
    bearing_sigma_deg: float = 1.0
    miss_rate: float = 0.2        # 見えていても読めないことがある割合（ぶれ・逆光）
    camera_x: float = 0.3         # カメラの取り付け位置（base_link の前方）[m]
    camera_z: float = 0.6
    clearance: float = 0.15       # 視線からこの距離より近くに物があると、さえぎられる [m]


def fake_detections(pose, markers: dict, p: CameraParams, rng, blockers=None):
    """ローバーの本当の姿勢 pose = (x, y, yaw)、マーカー {id: (x, y[, z])} から、写るマーカーを返す。

    blockers: 視線をさえぎる物の点 (N, 2)（map 座標。マーカー自身の柱の点は自動で除く）。
    戻り値: [(id, x, y, z)]（base_link 基準、誤差つき）。
    """
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    cx, cy = x + p.camera_x * c, y + p.camera_x * s
    half = math.radians(p.hfov_deg) / 2.0
    out = []
    for mid, m in markers.items():
        mx, my = m[0], m[1]
        mz = m[2] if len(m) > 2 else 0.6
        dx, dy = mx - cx, my - cy
        r = math.hypot(dx, dy)
        if not (p.min_range <= r <= p.max_range):
            continue
        bearing = math.atan2(dy, dx) - yaw
        bearing = math.atan2(math.sin(bearing), math.cos(bearing))
        if abs(bearing) > half:
            continue
        if blockers is not None and len(blockers) and _blocked(blockers, (cx, cy), (mx, my), p.clearance):
            continue
        if rng.random() < p.miss_rate:
            continue
        rn = r + rng.normal(0.0, p.range_sigma0 + p.range_sigma * r)
        bn = bearing + rng.normal(0.0, math.radians(p.bearing_sigma_deg))
        out.append((int(mid), p.camera_x + rn * math.cos(bn), rn * math.sin(bn), mz))
    return out


def _blocked(points, a, b, clearance):
    """a から b への視線の近く（clearance 以内）に物の点があるか。b のまわり 0.4 m（マーカーの柱）は除く。"""
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    d = b - a
    L = float(np.hypot(*d))
    if L < 1e-6:
        return False
    u = d / L
    rel = points - a
    t = rel @ u
    near_line = np.abs(rel[:, 0] * u[1] - rel[:, 1] * u[0]) < clearance
    between = (t > 0.3) & (t < L - 0.4)
    return bool(np.any(near_line & between))


def _aruco():
    import cv2
    aruco = cv2.aruco
    dictionary = aruco.getPredefinedDictionary(getattr(aruco, DICTIONARY))
    try:
        detector = aruco.ArucoDetector(dictionary, aruco.DetectorParameters())
        return cv2, lambda img: detector.detectMarkers(img)
    except AttributeError:                                  # OpenCV 4.6 以前
        params = aruco.DetectorParameters_create()
        return cv2, lambda img: aruco.detectMarkers(img, dictionary, parameters=params)


def ids_in_image(image) -> list:
    """画像（グレーまたはカラーの numpy 配列）に写っているマーカーの ID。"""
    cv2, detect = _aruco()
    if image.ndim == 3:
        image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    _, ids, _ = detect(image)
    return [] if ids is None else sorted(int(i) for i in ids.flatten())


def detect_markers(image, camera_matrix, dist_coeffs, marker_size: float):
    """画像からマーカーを見つけ、カメラ座標（光学座標系：x 右・y 下・z 前）の中心位置を返す。

    戻り値: [(id, x, y, z)] [m]。marker_size はマーカーの黒い枠の一辺 [m]。
    """
    cv2, detect = _aruco()
    if image.ndim == 3:
        image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = detect(image)
    if ids is None:
        return []
    h = marker_size / 2.0
    obj = np.array([[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]], dtype=np.float32)
    out = []
    K = np.asarray(camera_matrix, dtype=np.float64).reshape(3, 3)
    D = np.asarray(dist_coeffs, dtype=np.float64).ravel()
    for c, mid in zip(corners, ids.flatten()):
        ok, _rvec, tvec = cv2.solvePnP(obj, c.reshape(4, 2).astype(np.float32), K, D,
                                       flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if ok:
            t = tvec.ravel()
            out.append((int(mid), float(t[0]), float(t[1]), float(t[2])))
    return out


def optical_to_base(points, camera_x: float = 0.3, camera_z: float = 0.6, tilt_deg: float = 0.0):
    """カメラの光学座標系（x 右・y 下・z 前）の点を base_link（x 前・y 左・z 上）に直す（カメラは前向き）。

    tilt_deg: カメラの下向きの傾き [度]。実機では TF（base_link → camera_link）を使う。
    """
    t = math.radians(tilt_deg)
    out = []
    for mid, x, y, z in points:
        fx, fy, fz = z, -x, -y                 # 前・左・上
        fx, fz = fx * math.cos(t) + fz * math.sin(t), -fx * math.sin(t) + fz * math.cos(t)
        out.append((mid, camera_x + fx, fy, camera_z + fz))
    return out
