"""障害物の点をかたまり（クラスタ）に分け、スキャンをまたいで追いかけて、動いている物を見分ける（ROS に依存しない）。

本番では、ほかのチームのローバーが同じフィールドを同時に走る。動く物を止まった物と同じに扱うと、
  - 通ったあとが地図に「壁」として残り、道がふさがる
  - いまの位置しか見ないので、横から来る・正面から来るローバーをよけ遅れる
そこで、動かない座標（odom）で障害物の点をかたまりに分け、前のスキャンのかたまりと結び付けて速さを求める。

手順（1 スキャンごと）:
  1. cluster(): 点を cell 四方のマスに入れ、隣り合う（8 近傍）マスをつないでかたまりにする
     - 大きすぎる（max_extent より長い）かたまりは、壁・着陸船・斜面などの止まった物とみなし、追いかけない
     - 点が少なすぎるかたまり（min_points 未満）は無視する
  2. 前のスキャンのかたまり（トラック）と、近い順に結び付ける（gate 以内。速さの分だけ先の位置と比べる）
  3. 直近 window 秒の位置の変化から速さを求める
     - window 秒以上追いかけていて、速さ > moving_speed かつ 動いた距離 > moving_distance なら「動いている」
     - 一度「動いている」になったら、速さ < still_speed が still_time 秒続くまで「動いている」のまま
       （止まったローバーは、そのあとは止まった物として地図に書く）
  4. lost_time 秒見えなくなったトラックは消す

注意：近づくと見える面が変わるので、止まった岩でも中心は少し動いて見える（ふつう 0.1 m/s 未満）。
そのため速さだけでなく、動いた距離も見る。
"""

import math
from collections import deque
from dataclasses import dataclass, field

import numpy as np


@dataclass
class TrackerParams:
    cell: float = 0.3              # かたまりに分けるマスの大きさ [m]
    min_points: int = 5            # これより点が少ないかたまりは無視
    max_extent: float = 2.0        # これより長いかたまりは止まった物（壁など）とみなす [m]
    gate: float = 1.0              # 前のスキャンのかたまりと結び付ける距離 [m]
    window: float = 1.5            # 速さを求める時間 [s]
    min_track_time: float = 1.0    # これより短い間しか追いかけていなければ、動いているとは決めない [s]
    moving_speed: float = 0.15     # 動いているとみなす速さ [m/s]
    moving_distance: float = 0.25  # 　　　　〃　　　　　動いた距離（window 秒の間）[m]
    still_speed: float = 0.07      # 止まったとみなす速さ [m/s]
    still_time: float = 2.0        # 止まったとみなすまでの時間 [s]
    lost_time: float = 1.0         # 見えなくなってからトラックを消すまで [s]
    max_speed: float = 1.5         # これより速い動きは結び付けの間違い（かたまりの合体・分裂）とみなす [m/s]
    min_moving_points: int = 12    # 点がこれより少ないかたまりは「動いている」にしない（舞い上がった砂の塊）
    min_static: int = 3            # odom のずれを打ち消すのに使う、止まったトラックの最少数
    agree: float = 0.1             # 中央値からこれ以内に動いたトラックを「同じずれ」とみなす [m]
    extent_ratio: float = 0.8      # window 秒の間の大きさの変化が、動いた距離 × これ以上なら「動いている」にしない
    min_extent_change: float = 0.2  # 　ただし、これまでの変化は許す [m]


@dataclass
class Cluster:
    center: np.ndarray             # (2,) odom 座標
    radius: float                  # 中心からいちばん遠い点まで [m]
    extent: float                  # いちばん長い辺 [m]
    index: np.ndarray              # このかたまりの点の番号


@dataclass
class Track:
    id: int
    center: np.ndarray
    radius: float
    last_time: float
    first_time: float
    history: deque = field(default_factory=lambda: deque(maxlen=60))   # (時刻, x, y)
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(2))
    moving: bool = False
    still_since: float = None
    index: np.ndarray = None       # 今回のスキャンで結び付いた点の番号（なければ None）
    points: int = 0                # 今回のかたまりの点の数
    extents: deque = field(default_factory=lambda: deque(maxlen=60))   # (時刻, いちばん長い辺)

    def predict(self, t: float) -> np.ndarray:
        return self.center + self.velocity * max(0.0, t - self.last_time)


def cluster(points_xy: np.ndarray, p: TrackerParams = TrackerParams()):
    """点 (N, 2) をかたまりに分ける。追いかける大きさのかたまり（Cluster）のリストを返す。"""
    pts = np.asarray(points_xy, dtype=float).reshape(-1, 2)
    if len(pts) == 0:
        return []
    ij = np.floor(pts / p.cell).astype(np.int64)
    ij -= ij.min(axis=0)                              # 0 以上にして 1 つの整数の番号にする（axis=0 の unique は遅い）
    big = int(ij[:, 1].max()) + 1
    keys, inverse = np.unique(ij[:, 0] * big + ij[:, 1], return_inverse=True)
    inverse = inverse.reshape(-1)
    cells = np.c_[keys // big, keys % big]
    label, n_labels = _connected_cells(cells)
    point_label = label[inverse]
    out = []
    order = np.argsort(point_label, kind='stable')
    bounds = np.searchsorted(point_label[order], np.arange(n_labels + 1))
    counts = np.diff(bounds)
    for lab in np.nonzero(counts >= p.min_points)[0]:
        idx = order[bounds[lab]:bounds[lab + 1]]
        q = pts[idx]
        lo, hi = q.min(axis=0), q.max(axis=0)
        extent = float(max(hi - lo))
        if extent > p.max_extent:
            continue
        center = (lo + hi) / 2.0                    # 見える面の偏りが出にくいよう、点の平均ではなく外枠の中心
        radius = float(np.hypot(q[:, 0] - center[0], q[:, 1] - center[1]).max())
        out.append(Cluster(center, radius, extent, idx))
    return out


def _connected_cells(cells: np.ndarray):
    """マス (K, 2)（並べ替え済み・重複なし）の、8 近傍でつながったまとまりの番号 (K,) と、まとまりの数。

    Python のループで 1 マスずつたどると、点の多い場面で 1 スキャンに数十 ms かかった（Jetson ではその数倍）。
    隣り合うマスの組を numpy でまとめて求め、番号を「小さい方へそろえる」ことをくり返す（union-find の配列版）。
    """
    k = len(cells)
    if k == 0:
        return np.zeros(0, dtype=np.int64), 0
    off = cells.min(axis=0) - 1
    span = int(cells[:, 1].max() - off[1]) + 2
    key = (cells[:, 0] - off[0]) * span + (cells[:, 1] - off[1])     # 並べ替え済みのマスなので key も昇順
    us, vs = [], []
    for di, dj in ((1, 0), (0, 1), (1, 1), (1, -1)):
        nk = key + di * span + dj
        pos = np.searchsorted(key, nk)
        ok = pos < k
        ok[ok] = key[pos[ok]] == nk[ok]
        us.append(np.nonzero(ok)[0])
        vs.append(pos[ok])
    u, v = np.concatenate(us), np.concatenate(vs)
    label = np.arange(k)
    while len(u):
        lu, lv = label[u], label[v]
        diff = lu != lv
        if not diff.any():
            break
        m = np.minimum(lu[diff], lv[diff])
        np.minimum.at(label, lu[diff], m)
        np.minimum.at(label, lv[diff], m)
        while True:                                  # 根までたどる（pointer jumping）
            nxt = label[label]
            if np.array_equal(nxt, label):
                break
            label = nxt
    _, label = np.unique(label, return_inverse=True)
    return label.reshape(-1), int(label.max()) + 1


class MovingTracker:

    def __init__(self, p: TrackerParams = TrackerParams()):
        self.p = p
        self.tracks = []
        self.next_id = 1
        self.odom_shift = np.zeros(2)
        self.allow_new = True            # False の間は、新しく「動いている」にしない（坂の上など）

    def update(self, points_xy: np.ndarray, t: float, origin=None, max_range: float = None):
        """今回のスキャンの障害物の点（odom 座標）で更新する。戻り値：今回見えたトラックのリスト。

        origin・max_range を渡すと、中心が origin から max_range より遠いかたまりは追いかけない。
        （点を距離で切ってからかたまりにすると、範囲の境目にかかった物は、近づくほど中が見えてきて
        中心が動いたように見える。そのため、かたまりに分けてから中心の距離で選ぶ）
        """
        p = self.p
        clusters = cluster(points_xy, p)
        if origin is not None and max_range is not None:
            o = np.asarray(origin, dtype=float)[:2]
            clusters = [c for c in clusters if np.hypot(*(c.center - o)) <= max_range]
        for tr in self.tracks:
            tr.index = None
        # 近い組み合わせから順に結び付ける（予測した位置と比べる）
        pairs = []
        for ti, tr in enumerate(self.tracks):
            pred = tr.predict(t)
            for ci, c in enumerate(clusters):
                d = float(np.hypot(*(c.center - pred)))
                if d <= p.gate:
                    pairs.append((d, ti, ci))
        pairs.sort()
        used_t, used_c = set(), set()
        matched = []
        for d, ti, ci in pairs:
            if ti in used_t or ci in used_c:
                continue
            used_t.add(ti)
            used_c.add(ci)
            matched.append((ti, ci))
        self.compensate(matched, clusters)
        seen = []
        for ti, ci in matched:
            tr, c = self.tracks[ti], clusters[ci]
            dt = t - tr.last_time
            if dt > 1e-3 and np.hypot(*(c.center - tr.center)) / dt > p.max_speed:
                # 急に跳んだ（かたまりの合体・分裂）：これまでの記録を捨てて、そこから追いかけ直す
                tr.history.clear()
                tr.first_time = t
                tr.velocity = np.zeros(2)
            tr.center, tr.radius, tr.last_time, tr.index = c.center, c.radius, t, c.index
            tr.points = len(c.index)
            tr.extents.append((t, c.extent))
            tr.history.append((t, float(c.center[0]), float(c.center[1])))
            self._update_motion(tr, t)
            seen.append(tr)
        for ci, c in enumerate(clusters):
            if ci in used_c:
                continue
            tr = Track(self.next_id, c.center, c.radius, t, t, index=c.index)
            tr.history.append((t, float(c.center[0]), float(c.center[1])))
            self.next_id += 1
            self.tracks.append(tr)
            seen.append(tr)
        self.tracks = [tr for tr in self.tracks if t - tr.last_time <= p.lost_time]
        return seen

    def compensate(self, matched, clusters):
        """odom 座標そのもののずれ（LiDAR オドメトリが跳んだ・向きがずれた）を打ち消す。

        odom がずれると、止まった物がみんなそろって動いたように見え、まとめて「動いている」に
        なってしまった（trc-dev の trc_rovers、台地の上り下り。その場で回ると、向きのずれで周りが回って見えた）。
        止まっているトラックの前回 → 今回の位置から、回転＋平行移動（剛体変換）を最小二乗で求め、
        大半のトラックがそれで説明できれば odom のずれとみなし、これまでの記録を同じように動かす。
        止まったトラックが min_static 個より少ないときはしない。
        """
        p = self.p
        pairs = [(self.tracks[ti].center, clusters[ci].center) for ti, ci in matched if not self.tracks[ti].moving]
        if len(pairs) < p.min_static:
            return
        a = np.array([x for x, _ in pairs])
        b = np.array([y for _, y in pairs])
        inlier = np.ones(len(a), dtype=bool)
        for _ in range(2):                           # 1 回求めて、外れたもの（本当に動いた物）を除いてもう一度
            rot, trans = _rigid_fit(a[inlier], b[inlier])
            res = np.hypot(*(a @ rot.T + trans - b).T)
            inlier = res < p.agree
            if inlier.sum() < max(p.min_static, 0.5 * len(a)):
                return
        rot, trans = _rigid_fit(a[inlier], b[inlier])
        if np.hypot(*trans) < 1e-3 and abs(rot[1, 0]) < 1e-4:
            return
        self.odom_shift = trans
        for tr in self.tracks:
            tr.center = rot @ tr.center + trans
            tr.velocity = rot @ tr.velocity
            moved = [rot @ np.array([x, y]) + trans for _, x, y in tr.history]
            tr.history = deque(((tt, float(m[0]), float(m[1])) for (tt, _, _), m in zip(tr.history, moved)),
                               maxlen=tr.history.maxlen)

    def _update_motion(self, tr: Track, t: float):
        p = self.p
        h = [e for e in tr.history if e[0] >= t - p.window]
        if len(h) < 3 or h[-1][0] - h[0][0] < 0.3:
            return
        ts = np.array([e[0] for e in h])
        xy = np.array([[e[1], e[2]] for e in h])
        tm = ts - ts.mean()
        den = float((tm * tm).sum())
        v = (tm[:, None] * (xy - xy.mean(axis=0))).sum(axis=0) / den if den > 0 else np.zeros(2)  # 最小二乗の傾き
        tr.velocity = v
        speed = float(np.hypot(*v))
        moved = float(np.hypot(*(xy[-1] - xy[0])))
        if not tr.moving:
            # 大きさが変わるかたまり：見る向きで見え方が変わる地形（台地のふち・斜面の陰）や、物の一部が
            # 見え隠れしているもの。中心は動いて見えるが、物は動いていない（trc-dev の台地への上りで誤った）
            ext = [e for tt, e in tr.extents if tt >= t - p.window]
            # 片側だけ伸びるとき、大きさの変化は中心の動きの 2 倍になる。動く物なら、大きさはほとんど変わらない
            steady = len(ext) >= 2 and max(ext) - min(ext) < max(p.min_extent_change, p.extent_ratio * moved)
            if (self.allow_new and t - tr.first_time >= p.min_track_time and speed > p.moving_speed
                    and moved > p.moving_distance and tr.points >= p.min_moving_points and steady):
                tr.moving = True
                tr.still_since = None
        else:
            if speed < p.still_speed:
                if tr.still_since is None:
                    tr.still_since = t
                elif t - tr.still_since >= p.still_time:
                    tr.moving = False
            else:
                tr.still_since = None

    def moving_tracks(self, t: float = None):
        """「動いている」トラック。t を渡すと、その時刻に見えていたものだけ。"""
        return [tr for tr in self.tracks if tr.moving and (t is None or tr.last_time == t)]

    def moving_mask(self, n_points: int, t: float) -> np.ndarray:
        """今回のスキャンの点のうち、動いているかたまりに入った点の印。"""
        mask = np.zeros(n_points, dtype=bool)
        for tr in self.moving_tracks(t):
            if tr.index is not None:
                mask[tr.index] = True
        return mask

    def reset(self):
        self.tracks = []


def _rigid_fit(a: np.ndarray, b: np.ndarray):
    """b ≈ R a + t となる 2 次元の回転 R と平行移動 t（最小二乗、Kabsch 法）。"""
    ca, cb = a.mean(axis=0), b.mean(axis=0)
    h = (a - ca).T @ (b - cb)
    ang = math.atan2(h[0, 1] - h[1, 0], h[0, 0] + h[1, 1])
    c, s = math.cos(ang), math.sin(ang)
    rot = np.array([[c, -s], [s, c]])
    return rot, cb - rot @ ca


def speed_of(tr: Track) -> float:
    return float(math.hypot(*tr.velocity))
