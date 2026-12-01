import math

import numpy as np

from trc_navigation import marker_map as mm
from trc_navigation import mission as ms


def test_position_needs_enough_consistent_sightings():
    m = mm.MarkerMap(mm.MarkerMapParams(min_count=3, max_spread=0.5))
    rng = np.random.default_rng(0)
    m.add(5, (10.0, 2.0), 0.0, 8.0)
    m.add(5, (10.1, 2.1), 0.1, 8.0)
    assert m.position(5) is None                 # まだ 2 回
    m.add(5, (9.9, 1.9), 0.2, 8.0)
    p = m.position(5)
    assert p is not None and math.hypot(p[0] - 10.0, p[1] - 2.0) < 0.15
    # ばらばら（見間違い）なら分かったことにしない
    for k in range(5):
        m.add(7, (rng.uniform(-5, 5), rng.uniform(-5, 5)), k, 5.0)
    assert m.position(7) is None


def test_near_sightings_win():
    m = mm.MarkerMap(mm.MarkerMapParams(min_count=3, near_weight_range=4.0))
    for k in range(10):
        m.add(1, (11.0, 0.0), k, 9.0)            # 遠くから：1 m ずれている
    for k in range(3):
        m.add(1, (10.0, 0.0), 10 + k, 2.0)       # 近くから：正しい
    assert abs(m.position(1)[0] - 10.0) < 1e-6


def test_search_pattern_covers_area_from_start_side():
    pts = mm.search_pattern((0.0, 0.0), 8.0, (20.0, 0.0), spacing=4.0)
    assert pts[0] == (0.0, 0.0)
    assert all(math.hypot(*p) <= 8.0 + 1e-6 for p in pts)
    assert pts[1][0] > 3.9                       # 最初の円は、いまの位置（東）の側から
    inside = mm.search_pattern((0.0, 0.0), 8.0, (20.0, 0.0), spacing=4.0, inside=lambda x, y: x >= 0)
    assert all(p[0] >= 0 for p in inside)


def test_coverage_pattern_starts_near():
    pts = mm.coverage_pattern(((0.0, 40.0), (0.0, 30.0)), (38.0, 28.0), spacing=10.0)
    assert math.hypot(pts[0][0] - 38.0, pts[0][1] - 28.0) < 10.0
    assert len(pts) == 6


def test_parse_search_steps(tmp_path):
    markers = {11: (35.0, 134.0), 12: (35.00003, 134.0)}
    route = [
        {'checkpoint': [11, 12], 'name': 'CP1'},
        {'checkpoint': [21, 22], 'name': 'CP2', 'area': [35.0002, 134.0001], 'radius': 6},
        {'goal': {'id': 90}, 'name': 'ゴール', 'standoff': 1.2},
    ]
    steps = ms.parse_route(route, markers)
    assert not steps[0].search
    assert steps[1].search and steps[1].ids == (21, 22) and steps[1].radius == 6.0
    assert steps[2].search and steps[2].ids == (90,) and steps[2].area is None
    try:
        ms.parse_route([{'checkpoint': [31, 32]}], markers)
        assert False, '領域のない、対応表にない ID はエラー'
    except ValueError:
        pass
