"""シミュレーター：乱数で作る競技コース（ROS に依存しない）。

本番想定のコース（fake_world の TRC_*）は 1 つだけなので、そこで調整した値がほかの配置でも
通用するかが分からない。同じ決まり（競技説明編）のまま、配置を乱数で変えたコースを作る。

random_course(seed) が返すもの（fake_world.COURSES と同じ形に、地形と物体を足したもの）:
  markers   {id: (x, y)}     チェックポイントのマーカー（4 組 = 8 本）
  route     回る順番の候補（order: auto で、mission_node が順番と向きを決め直す）
  goal      ゴールのマーカー (x, y)
  field     競技フィールドの範囲 ((x0, x1), (y0, y1))
  order     'auto'
  features  地形（fake_terrain.Terrain に渡す）：小さな砂山と、斜面ゾーンの台地
  objects   物体の点（map 座標、地面 z = 0）：マーカーの柱・ゴール・着陸機・ほかのチームのマーカー・岩・テント
  rovers    ほかのチームのローバー（fake_sensors の rovers パラメータの書式。0〜3 台）
  heading_deg  スタートの向き（東から）
  overview  俯瞰撮影地点（台地の上。route に入れたかどうかは has_overview）
  info      人が読む説明（ログ用）

座標は map（スタート地点が原点、x がスタート時の前方、y が左）。同じ seed なら同じコースになる。

決まり（変えないもの）:
  - フィールドの広さ（TRC_FIELD と同じ）。スタートは原点、後ろにテント
  - チェックポイントは 4 つ。マーカーの間は 3.3〜3.5 m、向きはばらばら
  - 斜面ゾーンはフィールドの左側（y の大きい側）。手前は登れない急な斜面で、片側にゆるいスロープがある
  - チェックポイントを横切る通り道（手前・奥の 2.6 m）には岩を置かない（置くと通過できないコースになる）
"""

import math

import numpy as np

from trc_localization import fake_world
from trc_localization.fake_world import _box

FIELD = ((-3.0, 49.0), (-27.0, 42.0))
FREE = ((5.0, 45.0), (-22.0, 20.0))          # チェックポイント・ゴールを置く範囲（自由設計ゾーン）
GROUND_CENTER, GROUND_SIZE = (22.0, 7.0), 78.0


def _far(p, others, d):
    return all(math.hypot(p[0] - q[0], p[1] - q[1]) >= d for q in others)


def _plateau(rng):
    """斜面ゾーン：('plateau', x0, x1, y0, 高さ, 手前の斜面の長さ, 西の斜面の長さ, 東の斜面の長さ)。"""
    h = rng.uniform(2.0, 3.0)
    face_deg = rng.uniform(19.0, 25.0)                # 手前：登れない
    gentle_deg = rng.uniform(9.0, 13.0)               # ゆるいスロープ：登れる
    steep_deg = rng.uniform(20.0, 25.0)               # 反対側：登れない
    gentle_side = 'east' if rng.random() < 0.5 else 'west'
    face = h / math.tan(math.radians(face_deg))
    gentle = h / math.tan(math.radians(gentle_deg))
    steep = h / math.tan(math.radians(steep_deg))
    west, east = (steep, gentle) if gentle_side == 'east' else (gentle, steep)
    width = rng.uniform(16.0, 26.0)
    lo, hi = FIELD[0][0] + 1.0 + west, FIELD[0][1] - 1.0 - east - width   # スロープまでフィールドに入れる
    x0 = rng.uniform(lo, max(lo, hi))
    x1 = x0 + width
    y0 = rng.uniform(22.0, 26.0)
    info = (f'斜面ゾーン: x {x0:.0f}〜{x1:.0f}、y {y0:.0f} から {face_deg:.0f}° で高さ {h:.1f} m の台地、'
            f'{"東" if gentle_side == "east" else "西"}側に {gentle_deg:.0f}° のスロープ')
    return ('plateau', x0, x1, y0, h, face, west, east), (x0, x1, y0, face), info


def random_course(seed: int) -> dict:
    rng = np.random.default_rng(10_000 + int(seed))
    (fx0, fx1), (fy0, fy1) = FREE
    plateau, (px0, px1, py0, pface), pinfo = _plateau(rng)
    y_limit = min(fy1, py0 - 3.0)                     # 斜面の手前 3 m までに置く

    # チェックポイント 4 つ：中点はスタートから 8 m 以上・互いに 9 m 以上離す
    markers, mids, gates = {}, [], []
    tries = 0
    while len(mids) < 4:
        tries += 1
        if tries > 10_000:
            raise RuntimeError('チェックポイントを置けませんでした')
        m = (rng.uniform(fx0 + 2.0, fx1 - 2.0), rng.uniform(fy0 + 2.0, y_limit - 2.0))
        if math.hypot(*m) < 8.0 or not _far(m, mids, 9.0):
            continue
        gap, ang = rng.uniform(3.3, 3.5), rng.uniform(0.0, math.pi)
        ux, uy = math.cos(ang) * gap / 2, math.sin(ang) * gap / 2
        a, b = (m[0] - ux, m[1] - uy), (m[0] + ux, m[1] + uy)
        k = len(mids) + 1
        markers[10 * k + 1], markers[10 * k + 2] = a, b
        mids.append(m)
        nx, ny = -math.sin(ang), math.cos(ang)       # 線分に垂直な向き（横切る向き）
        gates.append([(m[0] + t * nx, m[1] + t * ny) for t in np.linspace(-2.6, 2.6, 9)])

    def free_spot(keep, d, xr=(fx0, fx1), yr=(fy0, y_limit), start=6.0):
        for _ in range(10_000):
            p = (rng.uniform(*xr), rng.uniform(*yr))
            if math.hypot(*p) >= start and _far(p, keep, d):
                return p
        raise RuntimeError('置く場所が見つかりませんでした')

    marker_pts = list(markers.values())
    goal = free_spot(mids + marker_pts, 6.0, start=8.0)
    lander = free_spot(mids + marker_pts + [goal], 4.0)
    others = []
    for _ in range(8):                                # ほかのチームのマーカー
        others.append(free_spot(mids + marker_pts + [goal, lander] + others, 2.5))

    # 地形：小さな砂山 4〜7 個（チェックポイントの真上は避ける）＋台地
    features = []
    hill_spots = []
    for _ in range(int(rng.integers(4, 8))):
        c = free_spot(mids + hill_spots, 4.0, start=4.0)
        hill_spots.append(c)
        s = rng.uniform(1.4, 2.5)
        features.append(('hill', c[0], c[1], rng.uniform(0.25, 0.6), s, s * rng.uniform(0.8, 1.2)))
    features.append(plateau)

    # 物体（map 座標、地面 z = 0）
    parts = [_box(rng, x, y, 0.2, 0.2, 1.2, 0.0, 300) for x, y in marker_pts + others + [goal]]
    parts.append(_box(rng, *lander, 0.9, 0.9, 1.0, rng.uniform(0, math.pi), 1200))
    for y in (-8.0, -4.0, 4.0, 8.0):                  # 競技テント（スタートの後ろ）
        parts.append(_box(rng, -4.0, y, 3.0, 3.0, 2.5, 0.0, 2500))
    keep_rocks = marker_pts + others + [goal, lander] + [p for g in gates for p in g]
    n_rocks = int(rng.integers(25, 41))
    rocks = 0
    for _ in range(20_000):
        if rocks >= n_rocks:
            break
        p = (rng.uniform(fx0 - 1.0, fx1 + 1.0), rng.uniform(fy0 - 2.0, y_limit))
        if math.hypot(*p) < 5.0 or not _far(p, keep_rocks, 1.8):
            continue
        size = rng.uniform(0.25, 0.6)
        parts.append(_box(rng, p[0], p[1], size, size * rng.uniform(0.7, 1.2), size * rng.uniform(0.5, 0.9),
                          rng.uniform(0, math.pi), 150))
        rocks += 1
    objects = np.vstack(parts)

    # 俯瞰撮影地点：台地の上（半分のコースで寄る）
    overview = (rng.uniform(px0 + 3.0, px1 - 3.0), min(FIELD[1][1] - 2.0, py0 + pface + rng.uniform(3.0, 6.0)))
    has_overview = bool(rng.random() < 0.5)

    # ほかのチームのローバー 0〜3 台：自由設計ゾーンの中を往復
    rovers = []
    for _ in range(int(rng.integers(0, 4))):
        a = free_spot([], 0.0, start=10.0)
        for _ in range(100):
            b = free_spot([], 0.0, start=6.0)
            if 10.0 <= math.hypot(b[0] - a[0], b[1] - a[1]) <= 22.0:
                break
        rovers.append((*a, *b, rng.uniform(0.2, 0.45), rng.uniform(0.0, 60.0)))

    order = list(rng.permutation(4))                  # 書く順番もばらばら（order: auto で並べ直す）
    route = [{'checkpoint': [10 * (k + 1) + 1, 10 * (k + 1) + 2], 'name': f'CP{k + 1}'} for k in order]
    if has_overview:
        route.insert(int(rng.integers(0, len(route) + 1)), {'latlon_map': overview, 'name': '俯瞰撮影地点'})
    route.append({'goal_map': goal, 'name': 'ゴール'})

    heading_deg = float(rng.uniform(0.0, 360.0))
    info = [f'乱数のコース {seed}: スタートの向き 東から {heading_deg:.0f}°', pinfo,
            f'チェックポイント中点 ' + '・'.join(f'({x:.0f}, {y:.0f})' for x, y in mids)
            + f'、ゴール ({goal[0]:.0f}, {goal[1]:.0f})、岩 {rocks} 個、砂山 {len(hill_spots)} 個',
            f'俯瞰撮影地点 {"(%.0f, %.0f) に寄る" % overview if has_overview else "には寄らない"}、'
            f'ほかのローバー {len(rovers)} 台']
    return {
        'markers': markers, 'route': route, 'goal': goal, 'field': FIELD, 'order': 'auto',
        'features': features, 'objects': objects, 'rovers': rovers_param(rovers),
        'heading_deg': heading_deg, 'overview': overview, 'has_overview': has_overview,
        'ground_center': GROUND_CENTER, 'ground_size': GROUND_SIZE, 'info': info,
        'others': others,
    }


def rovers_param(rovers) -> str:
    return '; '.join(','.join(f'{v:.2f}' for v in r) for r in rovers)


GOAL_ID = 90                 # シミュレーターのゴールのマーカーの ID
OTHER_ID0 = 101              # ほかのチームのマーカーの ID（101, 102, ...）


def aruco_markers(layout: str, course: dict = None) -> dict:
    """シミュレーターでカメラに写る ArUco マーカー {id: (x, y)}（map 座標）。

    チェックポイントのマーカー・ゴール（GOAL_ID）・ほかのチームのマーカー（OTHER_ID0〜、見分けの練習用）。
    """
    if layout == 'random' and course is not None:
        out = dict(course['markers'])
        out[GOAL_ID] = course['goal']
        others = course.get('others', [])
    elif layout == 'trc':
        out = dict(fake_world.TRC_MARKERS)
        out[GOAL_ID] = fake_world.TRC_GOAL
        others = fake_world.TRC_OTHER_MARKERS
    elif layout == 'checkpoints':
        out = dict(fake_world.CHECKPOINT_MARKERS)
        others = []
    else:
        return {}
    for k, p in enumerate(others):
        out[OTHER_ID0 + k] = p
    return out


def get_course(name: str) -> dict:
    """コース名から中身を返す。'random:7' なら乱数のコース 7、それ以外は fake_world.COURSES。"""
    if name.startswith('random:'):
        return random_course(int(name.split(':', 1)[1]))
    return fake_world.COURSES[name]
