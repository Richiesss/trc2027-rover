import math

import numpy as np

from trc_localization import fake_course as fc
from trc_localization import fake_terrain as ft


def test_same_seed_same_course_and_different_seeds_differ():
    a, b, c = fc.random_course(3), fc.random_course(3), fc.random_course(4)
    assert a['markers'] == b['markers'] and np.allclose(a['objects'], b['objects'])
    assert a['markers'] != c['markers']


def test_courses_follow_the_rules():
    (x0, x1), (y0, y1) = fc.FIELD
    for seed in range(1, 41):
        c = fc.random_course(seed)
        mk = c['markers']
        assert len(mk) == 8
        for k in range(1, 5):
            a, b = mk[10 * k + 1], mk[10 * k + 2]
            assert 3.3 <= math.hypot(a[0] - b[0], a[1] - b[1]) <= 3.5
            for x, y in (a, b):
                assert x0 + 3 < x < x1 - 3 and y0 + 3 < y < y1 - 3
        terrain = ft.Terrain('random', 0.0, features=c['features'])
        plateau = [f for f in c['features'] if f[0] == 'plateau'][0]
        h = plateau[4]
        ox, oy = c['overview']
        assert abs(float(terrain.height(ox, oy)) - h) < 0.3            # 俯瞰撮影地点は台地の上
        for x, y in list(mk.values()) + [c['goal']]:
            assert float(terrain.height(x, y)) < 1.0                    # マーカー・ゴールは斜面ゾーンの外
        # チェックポイントを横切る通り道（中点の手前・奥 2.6 m、幅 ±0.6 m）に物体がない（マーカーの柱は除く）
        objs = c['objects']
        for k in range(1, 5):
            a, b = np.array(mk[10 * k + 1]), np.array(mk[10 * k + 2])
            m, u = (a + b) / 2, (b - a) / np.linalg.norm(b - a)
            nrm = np.array([-u[1], u[0]])
            rel = objs[:, :2] - m
            along, across = rel @ nrm, rel @ u
            inside = (np.abs(along) < 2.6) & (np.abs(across) < 0.6)
            assert not inside.any(), (seed, k)


def test_gentle_side_is_climbable():
    for seed in range(1, 21):
        c = fc.random_course(seed)
        _, px0, px1, py0, h, face, west, east = [f for f in c['features'] if f[0] == 'plateau'][0]
        gentle = max(west, east)
        assert math.degrees(math.atan(h / gentle)) < 14.0              # ゆるい側は 13° 以下
        assert math.degrees(math.atan(h / face)) > 18.0                # 手前は登れない
