import math

import numpy as np

from trc_navigation import elevation_map as em
from trc_navigation import grid_planner as gp


def ramp_points(robot_xy=(0.0, 0.0), robot_z=0.0, rng=None):
    """x 10〜16 m に 20° の斜面、y > 6 の帯は 8° のゆるい坂、ほかは平ら。ローバーから見た高さで返す。"""
    rng = rng or np.random.default_rng(0)
    xy = np.c_[rng.uniform(-4.0, 22.0, 9000), rng.uniform(-10.0, 12.0, 9000)] + np.array(robot_xy)

    def h(x, y):
        steep = np.clip((x - 10.0) / 6.0, 0.0, 1.0) * 6.0 * math.tan(math.radians(20.0))
        gentle = np.clip((x - 10.0) / 6.0, 0.0, 1.0) * 6.0 * math.tan(math.radians(8.0))
        return np.where(y > 6.0, gentle, steep)
    return xy, h(xy[:, 0], xy[:, 1]) - robot_z, h


def test_align_finds_robot_height():
    m = em.ElevationMap()
    xy, z, h = ramp_points()
    m.add(xy, z)
    m.add(xy, z)
    m.add(xy, z)
    # ローバーが斜面の上（高さ 1.0 m）にいるときの点群：地図と合わせると高さ 1.0 が出る
    xy2, z2, _ = ramp_points(robot_z=1.0, rng=np.random.default_rng(1))
    rz, n = m.align(xy2, z2)
    assert n >= 20 and abs(rz - 1.0) < 0.05


def test_steep_is_lethal_gentle_is_costly():
    m = em.ElevationMap()
    for k in range(4):
        xy, z, _ = ramp_points(rng=np.random.default_rng(k))
        m.add(xy, z)
    lethal, extra = m.traversability()
    i, j = m.to_cell(13.0, 0.0)        # 20° の斜面
    assert lethal[i, j]
    i, j = m.to_cell(13.0, 9.0)        # 8° の坂
    assert not lethal[i, j] and 0.5 < extra[i, j] < m.p.slope_weight
    i, j = m.to_cell(5.0, 0.0)         # 平ら
    assert not lethal[i, j] and extra[i, j] < 0.3


def test_planner_uses_gentle_slope():
    m = em.ElevationMap()
    for k in range(4):
        xy, z, _ = ramp_points(rng=np.random.default_rng(k))
        m.add(xy, z)
    g = gp.ObstacleGrid(gp.GridParams())
    g.terrain_lethal, g.terrain_extra = m.traversability()
    _, j0 = g.to_cell(0.0, -10.0)          # 見えていない所（y < -10）を回り込まないよう、フィールドの外にする
    _, j1 = g.to_cell(0.0, 12.0)
    g.blocked[:, :j0] = True
    g.blocked[:, j1:] = True
    path = gp.plan_path(g, (5.0, 0.0), (18.0, 0.0))
    assert path is not None
    on_slope = path[(path[:, 0] > 10.5) & (path[:, 0] < 15.5)]
    assert len(on_slope) and on_slope[:, 1].min() > 6.0 - 0.3     # 急な斜面ではなく、ゆるい坂の帯を通る


def test_near_points_override_light_far_points():
    # 遠くから軽い重みで見た高さ（ずれ 0.3 m）は、近くで見た正しい高さですぐ上書きされる
    m = em.ElevationMap(em.ElevationParams(size=10.0, resolution=0.25))
    xy = np.array([[1.0, 1.0]])
    for _ in range(5):
        m.add(xy, np.array([0.3]), np.array([0.25]))
    for _ in range(3):
        m.add(xy, np.array([0.0]))
    i, j = m.to_cell(1.0, 1.0)
    assert abs(m.height[i, j]) < 0.1
    # 重みなしの点は、これまでどおり 1 回 1 として数える
    m2 = em.ElevationMap(em.ElevationParams(size=10.0, resolution=0.25))
    m2.add(xy, np.array([0.2]))
    assert m2.count[i, j] == 1.0 and abs(m2.height[i, j] - 0.2) < 1e-6


def test_far_only_steep_is_costly_not_lethal():
    # 遠くからだけ見た急な坂は、通れないにはせずとても通りにくくする。近くで見たら通れないになる
    rng = np.random.default_rng(1)
    xy, z, _ = ramp_points(rng=rng)
    m = em.ElevationMap(em.ElevationParams(size=60.0, resolution=0.25))
    m.add(xy, z, np.full(len(z), 0.25))
    i, j = m.to_cell(13.0, 0.0)
    lethal, extra = m.traversability()
    assert not lethal[i, j] and extra[i, j] >= m.p.unsure_steep_cost
    m.add(xy, z)
    lethal, _ = m.traversability()
    assert lethal[i, j]
