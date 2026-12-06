"""自律ミッションの目標（緯度・経度）を読み、経路計画のウェイポイントを作る計算（ROS に依存しない）。

TRC2027 自律ミッションのルール（競技説明編 1.2）に合わせている:
  - チェックポイントは、2 本の ArUco マーカーを結んだ線分。機体全体が線分を跨ぎ切ると通過
  - マーカーの座標は対応表（csv: id, 緯度, 経度）で渡される（各チーム 1 組だけ。他はおおよその領域）
  - エントリー部門は、人が座標をもとに通過目標点を設定して順に回ってよい

ミッションファイル（YAML）の例:

    markers_csv: markers.csv        # 対応表（このファイルからの相対パスでもよい）。なくてもよい
    route:
      - checkpoint: [2, 5]          # 対応表の ID 2 と ID 5 を結ぶ線分を横切る
        name: CP1
      - checkpoint:                 # 対応表にないマーカーは、座標を直接書く（推定した座標など）
          a: [35.536932, 134.210631]
          b: [35.536900, 134.210700]
      - latlon: [35.536784, 134.210739]   # この地点へ向かう
        name: 待機地点
      - goal: [35.536900, 134.210500]     # ゴールのマーカー。standoff [m] 手前で止まる（マーカーに触れない）
        standoff: 1.0
    field:                          # 競技フィールドの角（なくてもよい）。この外には出ない道筋を引く
      - [35.5372, 134.2103]
      - [35.5372, 134.2110]
      - [35.5366, 134.2110]
      - [35.5366, 134.2103]

位置が分からないマーカーは、カメラ（/aruco/detections）で探す:

      - checkpoint: [21, 22]          # 対応表にない ID：おおよその領域の中を探し、2 本とも見つけたら横切る
        area: [35.53702, 134.21071]   # おおよその領域の中心
        radius: 8                     # 半径 [m]
      - goal: {id: 90}                # ゴールのマーカーの ID（{image: goal.jpg} なら画像に写った ID を読む）
                                      # area・radius があればそこを、なければフィールド全体を探す

チェックポイントは「手前の点」と「奥の点」の 2 つのウェイポイントにする。
線分の中点を垂直に横切る向きで、手前はひとつ前の地点の側、奥は機体全体が跨ぎ切れる距離だけ先。
"""

import csv
import io
import math
import os
import re
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import yaml

LatLon = Tuple[float, float]
XY = Tuple[float, float]

_NUM = re.compile(r'[-+]?\d+(?:\.\d+)?')


def load_markers(path: str) -> Dict[int, LatLon]:
    """対応表（csv）を読む。'id, 緯度, 経度' の並びなら、見出しや空白・括弧があっても読める。"""
    with open(path, encoding='utf-8-sig') as f:
        return parse_markers(f.read())


def parse_markers(text: str) -> Dict[int, LatLon]:
    out = {}
    for row in csv.reader(io.StringIO(text)):
        nums = _NUM.findall(','.join(row))
        if len(nums) < 3:
            continue                                  # 見出しや空行
        try:
            mid = int(float(nums[0]))
            lat, lon = float(nums[1]), float(nums[2])
        except ValueError:
            continue
        if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
            raise ValueError(f'緯度・経度の範囲外です（ID {mid}: {lat}, {lon}）')
        if mid in out and out[mid] != (lat, lon):
            raise ValueError(f'ID {mid} が対応表に 2 回あり、座標が違います')
        out[mid] = (lat, lon)
    return out


@dataclass
class Step:
    kind: str                       # 'latlon'・'goal'・'checkpoint'
    name: str
    point: Optional[LatLon] = None  # latlon・goal のとき
    a: Optional[LatLon] = None      # checkpoint の 2 本のマーカー
    b: Optional[LatLon] = None
    ids: Tuple = field(default_factory=tuple)
    standoff: float = 0.0           # goal のとき、マーカーの何 m 手前で止まるか
    side: int = 0                   # checkpoint のとき、どちら側から横切るか（0 = ひとつ前の地点の側）
    search: bool = False            # 位置が分からず、カメラで探す（ids のマーカーを見つけて位置を求める）
    area: Optional[LatLon] = None   # 探すときの、おおよその領域の中心（なければフィールド全体を探す）
    radius: float = 0.0             # おおよその領域の半径 [m]


def _latlon(v, where) -> LatLon:
    if not (isinstance(v, (list, tuple)) and len(v) == 2):
        raise ValueError(f'{where}: [緯度, 経度] で書いてください: {v!r}')
    lat, lon = float(v[0]), float(v[1])
    if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
        raise ValueError(f'{where}: 緯度・経度の範囲外です: {v!r}')
    return lat, lon


def load_mission(path: str) -> List[Step]:
    with open(path, encoding='utf-8') as f:
        doc = yaml.safe_load(f) or {}
    markers = {}
    base_dir = os.path.dirname(os.path.abspath(path))
    if doc.get('markers_csv'):
        csv_path = doc['markers_csv']
        if not os.path.isabs(csv_path):
            csv_path = os.path.join(base_dir, csv_path)
        markers = load_markers(csv_path)
    return parse_route(doc.get('route') or [], markers, base_dir)


def goal_id_from_image(path: str) -> int:
    """ゴール付近の画像（運営が配る）に写っているマーカーの ID を読む。1 つだけ写っていなければエラー。"""
    import cv2
    from trc_navigation.goal_image import ids_in_image
    img = cv2.imread(path)
    if img is None:
        raise ValueError(f'ゴールの画像を読めません: {path}')
    ids = ids_in_image(img)
    if len(ids) != 1:
        raise ValueError(f'ゴールの画像に写っているマーカーが 1 つではありません（{ids}）。goal: {{id: ...}} で書いてください')
    return ids[0]


def _area(item, where):
    """おおよその領域（area: [緯度, 経度]、radius: m）。なければ (None, 0)。"""
    if 'area' not in item:
        return None, 0.0
    return _latlon(item['area'], where + ' の area'), float(item.get('radius', 8.0))


def load_order(path: str) -> str:
    """ミッションファイルの order：fixed（書いた順に回る、既定）/ auto（距離が最短になる順番と向きを自動で決める）。"""
    with open(path, encoding='utf-8') as f:
        doc = yaml.safe_load(f) or {}
    order = str(doc.get('order', 'fixed'))
    if order not in ('fixed', 'auto'):
        raise ValueError(f'order は fixed か auto: {order}')
    return order


def load_field(path: str) -> List[LatLon]:
    """ミッションファイルの field（競技フィールドの角の緯度・経度、3 つ以上）。なければ空。"""
    with open(path, encoding='utf-8') as f:
        doc = yaml.safe_load(f) or {}
    corners = [_latlon(v, f'field の {i} 番目') for i, v in enumerate(doc.get('field') or [], 1)]
    if corners and len(corners) < 3:
        raise ValueError('field は 3 つ以上の角で書いてください')
    return corners


def inside_polygon(x, y, poly) -> 'np.ndarray':
    """点 (x, y)（配列でよい）が多角形 poly [(x, y), ...] の中にあるか。"""
    import numpy as np
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)
    inside = np.zeros(np.broadcast(x, y).shape, dtype=bool)
    n = len(poly)
    for i in range(n):
        x0, y0 = poly[i]
        x1, y1 = poly[(i + 1) % n]
        if y0 == y1:
            continue
        crosses = (y0 > y) != (y1 > y)
        xc = x0 + (y - y0) * (x1 - x0) / (y1 - y0)
        inside ^= crosses & (x < xc)
    return inside


def parse_route(route, markers: Dict[int, LatLon], base_dir: str = '.') -> List[Step]:
    steps = []
    for i, item in enumerate(route, 1):
        where = f'route の {i} 番目'
        if not isinstance(item, dict):
            raise ValueError(f'{where}: checkpoint・latlon・goal のどれかを書いてください')
        if 'goal' in item:
            g = item['goal']
            name = str(item.get('name', 'ゴール'))
            standoff = float(item.get('standoff', 1.0))
            if isinstance(g, dict):
                # 位置が分からないゴール：マーカーの ID（または ID が写った画像）だけ分かっている。カメラで探す
                if 'id' in g:
                    gid = int(g['id'])
                elif 'image' in g:
                    img = g['image'] if os.path.isabs(g['image']) else os.path.join(base_dir, g['image'])
                    gid = goal_id_from_image(img)
                else:
                    raise ValueError(f'{where}: goal は [緯度, 経度] か {{id: マーカーの ID}} か {{image: 画像}}')
                area, radius = _area(g, where)
                steps.append(Step('goal', name, ids=(gid,), standoff=standoff, search=True, area=area, radius=radius))
            else:
                steps.append(Step('goal', name, point=_latlon(g, where), standoff=standoff))
        elif 'latlon' in item:
            steps.append(Step('latlon', str(item.get('name', f'地点{i}')), point=_latlon(item['latlon'], where)))
        elif 'checkpoint' in item:
            cp = item['checkpoint']
            if isinstance(cp, (list, tuple)) and len(cp) == 2 and all(isinstance(v, (int, float)) for v in cp) \
                    and all(float(v).is_integer() for v in cp):
                ids = tuple(int(v) for v in cp)
                missing = [m for m in ids if m not in markers]
                name = str(item.get('name', f'CP（ID{ids[0]}–ID{ids[1]}）'))
                if missing:
                    # 対応表にない：おおよその領域（area）が書いてあれば、そこでカメラで探す
                    area, radius = _area(item, where)
                    if area is None:
                        raise ValueError(f'{where}: 対応表に ID {missing} がありません'
                                         f'（探すなら area: [緯度, 経度] と radius を書いてください）')
                    steps.append(Step('checkpoint', name, ids=ids, search=True, area=area, radius=radius))
                    continue
                a, b = markers[ids[0]], markers[ids[1]]
            elif isinstance(cp, dict) and 'a' in cp and 'b' in cp:
                ids = ()
                a, b = _latlon(cp['a'], where + ' の a'), _latlon(cp['b'], where + ' の b')
                name = str(item.get('name', f'CP{i}'))
            else:
                raise ValueError(f'{where}: checkpoint は [ID, ID] か {{a: [緯度, 経度], b: [緯度, 経度]}}')
            steps.append(Step('checkpoint', name, a=a, b=b, ids=ids))
        else:
            raise ValueError(f'{where}: checkpoint・latlon・goal のどれかを書いてください')
    return steps


def crossing_points(a: XY, b: XY, came_from: XY, before: float, after: float):
    """チェックポイント（a–b の線分）を中点で垂直に横切る (手前の点, 奥の点, マーカー間の距離)。

    手前の点は came_from（ひとつ前の地点）の側に before [m]、奥の点は反対側に after [m]。
    """
    ax, ay = a
    bx, by = b
    gap = math.hypot(bx - ax, by - ay)
    if gap < 1e-6:
        raise ValueError('チェックポイントの 2 本のマーカーが同じ位置です')
    mx, my = (ax + bx) / 2.0, (ay + by) / 2.0
    nx, ny = -(by - ay) / gap, (bx - ax) / gap             # 線分に垂直な向き
    if (came_from[0] - mx) * nx + (came_from[1] - my) * ny > 0.0:
        nx, ny = -nx, -ny                                  # 手前（来た側）を -n に
    pre = (mx - nx * before, my - ny * before)
    post = (mx + nx * after, my + ny * after)
    return pre, post, gap


def crossed_fully(path: List[XY], a: XY, b: XY, half_length: float) -> bool:
    """通り道（ローバーの中心）が線分 a–b を横切り、そのあと half_length 以上先まで抜けたか。

    ローバーの中心が線分から half_length 進めば、機体全体が線分を跨ぎ切ったとみなす（ルール 1.2.6 B）。
    """
    ax, ay = a
    bx, by = b
    L = math.hypot(bx - ax, by - ay)
    ux, uy = (bx - ax) / L, (by - ay) / L

    def side(p):                   # 線分の直線からの符号付き距離
        return (p[0] - ax) * (-uy) + (p[1] - ay) * ux

    def along(p):                  # 線分に沿った位置（0〜L が線分の範囲）
        return (p[0] - ax) * ux + (p[1] - ay) * uy

    for i in range(1, len(path)):
        s0, s1 = side(path[i - 1]), side(path[i])
        if s0 == s1 or (s0 > 0) == (s1 > 0):
            continue
        t = s0 / (s0 - s1)
        cross = (path[i - 1][0] + t * (path[i][0] - path[i - 1][0]),
                 path[i - 1][1] + t * (path[i][1] - path[i - 1][1]))
        if not (0.0 <= along(cross) <= L):
            continue                                       # 線分の外（マーカーの外側）を通った
        sign = 1.0 if s1 > 0 else -1.0
        for p in path[i:]:
            if sign * side(p) >= half_length:
                return True
            if sign * side(p) < 0:
                break                                      # 跨ぎ切る前に戻った
    return False


def approach_point(goal, came_from, standoff: float):
    """came_from から goal へ向かい、goal の standoff [m] 手前の点（ゴールのマーカーに触れないため）。"""
    dx, dy = goal[0] - came_from[0], goal[1] - came_from[1]
    d = math.hypot(dx, dy)
    if d <= standoff or d < 1e-6:
        return came_from
    return goal[0] - dx / d * standoff, goal[1] - dy / d * standoff


def _dist(p, q):
    return math.hypot(q[0] - p[0], q[1] - p[1])


def plan_order(start: XY, items, before: float, after: float, goal: XY = None, cost=_dist, max_exact: int = 8):
    """回る順番と、チェックポイントを横切る向きを決める（移動距離の合計が最短）。

    items: [('point', (x, y)) か ('checkpoint', a, b)]（map 座標）。goal があれば最後に必ず寄る。
    cost(p, q): 2 点間の移動のかかり具合（既定は直線距離）。
    戻り値: (順番 [items の番号], 向き [+1 / -1、point は 0], 合計)。
    個数が max_exact 以下なら全通り（順番 × 向き）を調べ、多いときは近い順に選ぶ。
    """
    import itertools
    opts = []                                         # items ごとの [(入る点, 出る点, 向き)]
    for it in items:
        if it[0] == 'point':
            opts.append([(it[1], it[1], 0)])
            continue
        a, b = it[1], it[2]
        mx, my = (a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0
        gap = _dist(a, b)
        nx, ny = -(b[1] - a[1]) / gap, (b[0] - a[0]) / gap
        o = []
        for side in (1, -1):
            pre, post, _ = crossing_points(a, b, (mx + side * nx * 10.0, my + side * ny * 10.0), before, after)
            o.append((pre, post, side))
        opts.append(o)

    def evaluate(perm):
        cur = [(0.0, start, [])]                      # (かかり具合, いまの位置, 向きの並び)
        for k in perm:
            nxt = []
            for entry, exit_, side in opts[k]:
                c0, e0, ch0 = min(cur, key=lambda t: t[0] + cost(t[1], entry))
                nxt.append((c0 + cost(e0, entry) + cost(entry, exit_), exit_, ch0 + [side]))
            cur = nxt
        if goal is not None:
            cur = [(c + cost(e, goal), e, ch) for c, e, ch in cur]
        return min(cur, key=lambda t: t[0])

    n = len(items)
    if n == 0:
        return [], [], (cost(start, goal) if goal is not None else 0.0)
    if n <= max_exact:
        best = None
        for perm in itertools.permutations(range(n)):
            c, _, sides = evaluate(perm)
            if best is None or c < best[0]:
                best = (c, list(perm), sides)
        return best[1], best[2], best[0]
    # 多いときは、いまの位置からいちばん近いものを順に選ぶ
    left, pos, order = list(range(n)), start, []
    while left:
        k = min(left, key=lambda i: min(cost(pos, e) for e, _, _ in opts[i]))
        order.append(k)
        left.remove(k)
        pos = min(opts[k], key=lambda o: cost(pos, o[0]))[1]
    c, _, sides = evaluate(order)
    return order, sides, c


def latlon_distance(ll_a, ll_b) -> float:
    """緯度・経度 2 点の距離 [m]（近い 2 点なので平面で近似）。"""
    lat0 = math.radians((ll_a[0] + ll_b[0]) / 2.0)
    r = 6378137.0
    dn = math.radians(ll_b[0] - ll_a[0]) * r
    de = math.radians(ll_b[1] - ll_a[1]) * r * math.cos(lat0)
    return math.hypot(de, dn)


def same_distance(ll_a, ll_b, xy_a, xy_b, tol: float = 0.3, rel: float = 0.01) -> bool:
    """緯度・経度 2 点の距離と、map 座標に直した 2 点の距離が合っているか（回転・平行移動では距離は変わらない）。"""
    d_ll = latlon_distance(ll_a, ll_b)
    d_xy = math.hypot(xy_b[0] - xy_a[0], xy_b[1] - xy_a[1])
    return abs(d_ll - d_xy) <= tol + rel * d_ll
