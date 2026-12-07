"""ArUco マーカーの検出（ROS に依存しない）。

大会のマーカーは DICT_7x7_1000。検出したマーカーは、ローバー基準（base_link）の位置 (x, y, z) と ID にして、
/aruco/detections（PointCloud2、フィールド x, y, z, id）に出す。実機（aruco_detector_node）も
シミュレーター（trc_sim の fake_camera.py）も同じ形で出すので、使う側（mission_node）は区別しない。

  detect_markers()    実機用：画像から OpenCV（cv2.aruco）で見つけ、カメラ座標の位置を求める
  ids_in_image()      画像に写っている ID だけ
"""

import math

import numpy as np

DICTIONARY = 'DICT_7X7_1000'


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
