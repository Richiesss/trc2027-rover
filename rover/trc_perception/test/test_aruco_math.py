import math

import numpy as np
import pytest

from trc_perception import aruco_math as am


def test_fake_detections_fov_range_and_blocking():
    p = am.CameraParams(miss_rate=0.0, range_sigma=0.0, range_sigma0=0.0, bearing_sigma_deg=0.0)
    rng = np.random.default_rng(0)
    markers = {1: (5.0, 0.0), 2: (5.0, 6.0), 3: (20.0, 0.0), 4: (-5.0, 0.0)}
    out = am.fake_detections((0.0, 0.0, 0.0), markers, p, rng)
    ids = [d[0] for d in out]
    assert ids == [1]                          # 2 は画角の外、3 は遠すぎ、4 は後ろ
    _, x, y, _ = out[0]
    assert abs(x - 5.0) < 1e-6 and abs(y) < 1e-6
    # 向きを変えると、base_link 基準の位置も回る
    out = am.fake_detections((0.0, 0.0, math.radians(50.0)), markers, p, rng)
    assert [d[0] for d in out] == [2]
    # 間に岩があると見えない（マーカー自身の柱の点では、さえぎられない）
    rock = np.array([[2.5, 0.05], [2.5, -0.05]])
    post = np.array([[5.0, 0.1], [5.1, 0.0]])
    assert am.fake_detections((0.0, 0.0, 0.0), markers, p, rng, blockers=rock) == []
    assert len(am.fake_detections((0.0, 0.0, 0.0), markers, p, rng, blockers=post)) == 1


def test_optical_to_base():
    (mid, x, y, z), = am.optical_to_base([(7, 0.5, 0.0, 4.0)], camera_x=0.3, camera_z=0.6)
    assert mid == 7 and abs(x - 4.3) < 1e-9 and abs(y + 0.5) < 1e-9 and abs(z - 0.6) < 1e-9


def _marker_image(mid, px=300, margin=100):
    cv2 = pytest.importorskip('cv2')
    if not hasattr(cv2, 'aruco'):
        pytest.skip('cv2.aruco がない')
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_7X7_1000)
    try:
        m = cv2.aruco.generateImageMarker(d, mid, px)
    except AttributeError:
        m = cv2.aruco.drawMarker(d, mid, px)
    img = np.full((px + 2 * margin, px + 2 * margin), 255, np.uint8)
    img[margin:margin + px, margin:margin + px] = m
    return img


def test_ids_in_image_and_pose():
    img = _marker_image(123)
    assert am.ids_in_image(img) == [123]
    # 画像の真ん中に一辺 300 px で写っている。焦点距離 600 px なら、一辺 0.2 m のマーカーは 0.4 m 先
    h, w = img.shape
    K = [[600.0, 0, w / 2], [0, 600.0, h / 2], [0, 0, 1]]
    (mid, x, y, z), = am.detect_markers(img, K, [0, 0, 0, 0, 0], 0.2)
    assert mid == 123 and abs(z - 0.4) < 0.01 and abs(x) < 0.01 and abs(y) < 0.01
