"""見つけた ArUco マーカーの地図（ROS に依存しない）。

カメラの検出（ローバー基準の位置）を、そのときのローバーの姿勢で map 座標に直して ID ごとにためる。
位置は、ためた点の中央値（外れ値に強い）。何度も見えて、ばらつきが小さければ「位置が分かった」とする。

  add(id, (x, y), t)      map 座標の 1 回分の検出を足す
  position(id)            位置（分かっていなければ None）
  search_pattern(...)     おおよその領域を探して回るウェイポイント
"""

import math
from dataclasses import dataclass

import numpy as np


@dataclass
class MarkerMapParams:
    min_count: int = 3          # これだけ見えたら位置が分かったとする
    max_spread: float = 0.5     # 検出のばらつき（中央値からの距離の中央値）がこれ以下 [m]
    keep: int = 60              # ID ごとにためる数（古いものから捨てる）
    near_weight_range: float = 4.0   # これより近くで見た検出を優先する [m]（遠いほど誤差が大きい）


class MarkerMap:
    def __init__(self, p: MarkerMapParams = MarkerMapParams()):
        self.p = p
        self.obs = {}               # id → [(x, y, 距離, t)]

    def add(self, mid: int, xy, t: float, distance: float = 0.0):
        lst = self.obs.setdefault(int(mid), [])
        lst.append((float(xy[0]), float(xy[1]), float(distance), float(t)))
        if len(lst) > self.p.keep:
            # 遠くから見たものから捨てる（近くで見たほうが正確）
            lst.sort(key=lambda o: (o[2], -o[3]))
            del lst[self.p.keep:]

    def count(self, mid: int) -> int:
        return len(self.obs.get(int(mid), []))

    def _points(self, mid):
        lst = self.obs.get(int(mid), [])
        if not lst:
            return None
        a = np.array([(o[0], o[1], o[2]) for o in lst])
        near = a[a[:, 2] <= self.p.near_weight_range]
        if len(near) >= self.p.min_count:          # 近くで十分見えていれば、それだけ使う
            a = near
        return a[:, :2]

    def estimate(self, mid: int):
        """(位置, 数, ばらつき)。見えていなければ None。"""
        pts = self._points(mid)
        if pts is None:
            return None
        med = np.median(pts, axis=0)
        spread = float(np.median(np.hypot(*(pts - med).T)))
        return (float(med[0]), float(med[1])), len(pts), spread

    def position(self, mid: int):
        """位置が分かっていれば (x, y)、まだなら None。"""
        e = self.estimate(mid)
        if e is None:
            return None
        xy, n, spread = e
        if n < self.p.min_count or spread > self.p.max_spread:
            return None
        return xy

    def seen_ids(self):
        return sorted(self.obs)


def search_pattern(center, radius: float, start, spacing: float = 6.0, inside=None):
    """おおよその領域（中心 center・半径 radius）を探して回るウェイポイント。

    中心を通る同心円の上に、spacing [m] ごとに点を置いた渦巻き。いまの位置 start に近いところから回る。
    カメラは前しか見えないので、中心→外へ回る（近づくときに中心のあたりが前に見える）。
    inside(x, y) が False を返す点（フィールドの外・登れない所）は除く。
    """
    cx, cy = center
    pts = [(cx, cy)]
    r = spacing
    while r <= radius + 1e-6:
        n = max(4, int(math.ceil(2 * math.pi * r / spacing)))
        a0 = math.atan2(start[1] - cy, start[0] - cx)           # いまの位置の側から回り始める
        for k in range(n):
            a = a0 + 2 * math.pi * k / n
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
        r += spacing
    if inside is not None:
        pts = [p for p in pts if inside(*p)]
    return pts


def coverage_pattern(bounds, start, spacing: float = 10.0, inside=None):
    """フィールド全体を往復して回るウェイポイント（ゴールの位置がまったく分からないとき）。

    bounds = ((x0, x1), (y0, y1))。いまの位置に近い端から、x の向きに往復する。
    """
    (x0, x1), (y0, y1) = bounds
    ys = list(np.arange(y0 + spacing / 2, y1, spacing))
    if abs(start[1] - ys[-1]) < abs(start[1] - ys[0]):
        ys.reverse()
    left_first = abs(start[0] - x0) <= abs(start[0] - x1)
    pts = []
    for i, y in enumerate(ys):
        xs = (x0 + spacing / 2, x1 - spacing / 2)
        if (i % 2 == 1) == left_first:
            xs = xs[::-1]
        pts += [(xs[0], float(y)), (xs[1], float(y))]
    if inside is not None:
        pts = [p for p in pts if inside(*p)]
    return pts
