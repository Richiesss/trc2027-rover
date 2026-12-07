"""シミュレーターのカメラ：本当の位置から「カメラに写るマーカー」を選び、誤差を足す（ROS に依存しない）。

出力は実機のマーカー検出（trc_perception の aruco_detector_node）と同じ /aruco/detections の形
（base_link 基準の x, y, z と ID）。I/F 表 7 章の約束だけに合わせ、マーカー検出のファイルは使わない。
"""

import math
from dataclasses import dataclass

import numpy as np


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
