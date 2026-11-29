import numpy as np

from trc_perception import tracker as tk


def box(cx, cy, rng, n=80, lx=1.0, ly=0.8):
    return np.c_[cx + rng.uniform(-lx / 2, lx / 2, n), cy + rng.uniform(-ly / 2, ly / 2, n)]


def test_cluster_splits_and_skips_walls():
    rng = np.random.default_rng(0)
    wall = np.c_[np.linspace(0, 6, 200), np.full(200, 5.0)]
    pts = np.vstack([box(0, 0, rng), box(4, 0, rng), wall, [[10, 10]]])
    cs = tk.cluster(pts)
    centers = sorted(round(float(c.center[0])) for c in cs)
    assert centers == [0, 4]                      # 壁（6 m）と 1 点だけのものは除く


def test_moving_box_is_detected_with_velocity():
    rng = np.random.default_rng(1)
    tr = tk.MovingTracker()
    for k in range(25):                           # 10 Hz で 2.5 秒、y 方向に 0.4 m/s
        t = k * 0.1
        tr.update(box(5.0, -3.0 + 0.4 * t, rng), t)
    m = tr.moving_tracks(t)
    assert len(m) == 1
    assert abs(m[0].velocity[1] - 0.4) < 0.1 and abs(m[0].velocity[0]) < 0.1


def test_still_and_jittering_objects_are_not_moving():
    rng = np.random.default_rng(2)
    tr = tk.MovingTracker()
    for k in range(40):
        t = k * 0.1
        # 止まった箱と、見える面が変わって中心が 0.05 m/s でずれていく岩
        pts = np.vstack([box(5.0, 0.0, rng), box(2.0, 3.0 + 0.05 * t, rng, lx=0.6, ly=0.6)])
        tr.update(pts, t)
    assert tr.moving_tracks() == []


def test_stopped_rover_becomes_static_again():
    rng = np.random.default_rng(3)
    tr = tk.MovingTracker()
    t = 0.0
    for k in range(20):
        t = k * 0.1
        tr.update(box(0.4 * t, 0.0, rng), t)
    assert tr.moving_tracks()
    x = 0.4 * t
    for k in range(20, 70):                       # 止まって 5 秒
        t = k * 0.1
        tr.update(box(x, 0.0, rng), t)
    assert tr.moving_tracks() == []


def test_moving_mask_marks_points():
    rng = np.random.default_rng(4)
    tr = tk.MovingTracker()
    for k in range(20):
        t = k * 0.1
        pts = np.vstack([box(0.0, 0.4 * t, rng), box(6.0, 0.0, rng)])
        tr.update(pts, t)
    mask = tr.moving_mask(len(pts), t)
    assert mask[:80].all() and not mask[80:].any()


def test_odom_jump_does_not_make_static_objects_move():
    rng = np.random.default_rng(5)
    tr = tk.MovingTracker()
    centers = [(3, 3), (-4, 2), (6, -5), (1, -7), (-6, -6)]
    for k in range(40):
        t = k * 0.1
        jump = 0.6 if k >= 15 else 0.0               # 1.5 秒後に odom が 0.6 m 跳んだ
        drift = 0.05 * max(0, k - 25)                # そのあと 0.5 m/s でずれ続ける
        pts = np.vstack([box(cx + jump + drift, cy, rng) for cx, cy in centers])
        tr.update(pts, t)
    assert tr.moving_tracks() == []


def test_mover_detected_among_drifting_static_objects():
    rng = np.random.default_rng(6)
    tr = tk.MovingTracker()
    centers = [(3, 3), (-4, 2), (6, -5), (1, -7)]
    for k in range(30):
        t = k * 0.1
        drift = 0.03 * k                             # odom が 0.3 m/s でずれる
        pts = np.vstack([box(cx + drift, cy, rng) for cx, cy in centers] + [box(0.0 + drift, 0.4 * t - 6, rng)])
        tr.update(pts, t)
    m = tr.moving_tracks(t)
    assert len(m) == 1 and abs(m[0].velocity[1] - 0.4) < 0.1


def test_growing_cluster_is_not_moving():
    rng = np.random.default_rng(7)
    tr = tk.MovingTracker()
    for k in range(30):                              # 見え方が変わって、片側だけ 0.4 m/s で伸びていく（ふちの見え隠れ）
        t = k * 0.1
        length = 0.4 + 0.04 * k
        pts = np.c_[rng.uniform(0.0, length, 80) + 4.0, rng.uniform(-0.2, 0.2, 80)]
        tr.update(pts, t)
    assert tr.moving_tracks() == []


def test_odom_rotation_error_does_not_make_static_objects_move():
    rng = np.random.default_rng(8)
    tr = tk.MovingTracker()
    centers = np.array([(3, 3), (-4, 2), (6, -5), (1, -7), (-6, -6)], dtype=float)
    for k in range(40):
        t = k * 0.1
        a = 0.15 * t                                  # odom の向きが 0.15 rad/s でずれていく（その場で回っている間）
        c, s = np.cos(a), np.sin(a)
        rc = centers @ np.array([[c, -s], [s, c]]).T
        pts = np.vstack([box(x, y, rng) for x, y in rc])
        tr.update(pts, t)
    assert tr.moving_tracks() == []
