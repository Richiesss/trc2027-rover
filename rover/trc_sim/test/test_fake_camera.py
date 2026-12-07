import math

import numpy as np

from trc_sim import fake_camera as am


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
