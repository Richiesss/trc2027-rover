"""高さの地図（2.5 次元）と、そこから求める「通りやすさ」（ROS に依存しない）。

LiDAR の地面の点（急な斜面の点も含む）を、map 座標のマス（resolution 四方）ごとに書きため、
地面の高さを覚える。高さの基準は「スタート地点の地面 = 0」。

ローバー自身の高さ：位置推定は平面（x, y, 向き）なので、ローバーの高さは別に求める。
  1 回分の点群（ローバーの地面からの高さ）と、すでに地図にあるマスの高さを比べ、
  「地図の高さ − 点群の高さ」のまん中の値をローバーの高さとする（align）。
  地図がまだない所（スタート直後）は 0 から始める。

通りやすさ（traversability）：
  高さをまわり 3×3 マスでならしてから、前後・左右に slope_cells マス離れたマスとの差で勾配を求める。
  勾配が max_grade を超えるマスは「通れない」、それより緩い坂は (勾配 / max_grade)^2 × slope_weight だけ
  1 マス進むのに余分にかかるとする（A* の道筋が急な坂を避け、ゆるいスロープを選ぶようになる）。
  見えていないマスは unknown_cost だけ余分にかかる（見えている平らな所を少し好む）。
"""

from dataclasses import dataclass

import numpy as np


@dataclass
class ElevationParams:
    size: float = 120.0           # 地図の一辺 [m]（原点が真ん中。ObstacleGrid と同じにする）
    resolution: float = 0.25      # マスの大きさ [m]（ObstacleGrid と同じにする）
    max_count: int = 30           # マスの高さは、最近のこの回数分くらいの平均（古い値は少しずつ忘れる）
    min_count_align: int = 3      # ローバーの高さ合わせに使うマスは、これ以上見えたもの
    min_align_cells: int = 20     # これだけのマスで比べられたら、ローバーの高さを更新する
    slope_cells: int = 2          # 勾配を求めるときに比べるマスの距離（0.25 m × 2 = 0.5 m ずつ前後）
    max_grade: float = 0.30       # これより急な坂は通れない（0.30 ≈ 16.7°）
    slope_weight: float = 4.0     # 坂の通りにくさの重み
    unknown_cost: float = 0.3     # 見えていないマスの通りにくさ
    sure_weight: float = 0.5      # この重み以上の点（近くで見た点）が入ったマスだけ「通れない」にできる
    unsure_steep_cost: float = 6.0  # 遠くからしか見ていない急なマスの通りにくさ（通れないにはしない）


class ElevationMap:
    def __init__(self, p: ElevationParams = ElevationParams()):
        self.p = p
        self.n = int(round(p.size / p.resolution))
        self.origin = -p.size / 2.0
        self.height = np.zeros((self.n, self.n), dtype=np.float32)
        self.count = np.zeros((self.n, self.n), dtype=np.float32)
        self.best = np.zeros((self.n, self.n), dtype=np.float32)   # マスに入った点の重みのいちばん大きい値
        self.robot_z = 0.0
        self._trav = None                       # 通りやすさの計算結果（高さが変わったら作り直す）

    def to_cell(self, x, y):
        r = self.p.resolution
        return (np.floor((np.asarray(x) - self.origin) / r).astype(np.int64),
                np.floor((np.asarray(y) - self.origin) / r).astype(np.int64))

    def _cells(self, xy):
        i, j = self.to_cell(xy[:, 0], xy[:, 1])
        ok = (i >= 0) & (i < self.n) & (j >= 0) & (j < self.n)
        return i, j, ok

    def align(self, xy_map: np.ndarray, z_local: np.ndarray):
        """点群の高さ（ローバーの地面から）と地図を比べて、ローバーの高さを求める。

        戻り値: (高さ, 比べたマスの数)。比べられるマスが少なければ、前の値のまま。
        """
        if len(xy_map) == 0:
            return self.robot_z, 0
        i, j, ok = self._cells(xy_map)
        i, j, z = i[ok], j[ok], z_local[ok]
        known = self.count[i, j] >= self.p.min_count_align
        if known.sum() >= self.p.min_align_cells:
            self.robot_z = float(np.median(self.height[i[known], j[known]] - z[known]))
        return self.robot_z, int(known.sum())

    def add(self, xy_map: np.ndarray, z_local: np.ndarray, weight=None):
        """1 回分の地面の点（map 座標の x, y と、ローバーの地面からの高さ）を書き足す。

        weight: 点ごとの重み（0〜1、省略時は 1）。遠くの点は傾きの誤差で高さがずれやすいので軽くし、
        近づいてから見た点で上書きされやすくする。
        """
        if len(xy_map) == 0:
            return
        i, j, ok = self._cells(xy_map)
        wt = np.ones(len(xy_map)) if weight is None else np.asarray(weight, dtype=float)
        i, j, z, wt = i[ok], j[ok], z_local[ok] + self.robot_z, wt[ok]
        # このスキャンでのマスごとの平均
        key = i * self.n + j
        uk, inv = np.unique(key, return_inverse=True)
        s = np.zeros(len(uk))
        c = np.zeros(len(uk))
        n_pts = np.zeros(len(uk))
        np.add.at(s, inv, z * wt)
        np.add.at(c, inv, wt)
        np.add.at(n_pts, inv, 1.0)
        ci, cj = uk // self.n, uk % self.n
        scan = s / np.maximum(c, 1e-9)
        sw = c / n_pts                          # このスキャンでのマスの重み（点の重みの平均）
        w = np.minimum(self.count[ci, cj], self.p.max_count)
        self.height[ci, cj] = (self.height[ci, cj] * w + scan * sw) / (w + sw)
        self.count[ci, cj] = w + sw
        top = np.zeros(len(uk))
        np.maximum.at(top, inv, wt)
        self.best[ci, cj] = np.maximum(self.best[ci, cj], top)
        self._trav = None

    def known(self) -> np.ndarray:
        return self.count > 0

    def grade(self) -> np.ndarray:
        """マスごとの勾配の大きさ（見えていないマスは 0）。"""
        n = self.n
        ok = self.known()
        val = np.where(ok, self.height, 0.0)
        acc = np.zeros((n, n))
        cnt = np.zeros((n, n))
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                acc[max(dx, 0):n + min(dx, 0), max(dy, 0):n + min(dy, 0)] += \
                    val[max(-dx, 0):n + min(-dx, 0), max(-dy, 0):n + min(-dy, 0)]
                cnt[max(dx, 0):n + min(dx, 0), max(dy, 0):n + min(dy, 0)] += \
                    ok[max(-dx, 0):n + min(-dx, 0), max(-dy, 0):n + min(-dy, 0)]
        smooth = np.where(cnt > 0, acc / np.maximum(cnt, 1.0), np.nan)
        k = self.p.slope_cells
        span = 2 * k * self.p.resolution
        gx = np.zeros((n, n))
        gy = np.zeros((n, n))
        gx[k:n - k, :] = (smooth[2 * k:, :] - smooth[:n - 2 * k, :]) / span
        gy[:, k:n - k] = (smooth[:, 2 * k:] - smooth[:, :n - 2 * k]) / span
        return np.where(ok, np.hypot(np.nan_to_num(gx), np.nan_to_num(gy)), 0.0)

    def traversability(self):
        """(通れないマス bool, 余分にかかる量 float)。高さが変わっていなければ前の結果を使う。"""
        if self._trav is None:
            g = self.grade()
            ok = self.known()
            steep = ok & (g > self.p.max_grade)
            # 遠くからしか見ていないマスは高さの誤差が大きいので、急でも「通れない」にはせず、とても通りにくいとする。
            # 近づいて見えたら通れないに変わる（遠くの坂を早めに避けつつ、誤差で道がふさがらないように）
            sure = self.best >= self.p.sure_weight
            lethal = steep & sure
            extra = np.where(ok, self.p.slope_weight * np.minimum(g / self.p.max_grade, 1.0) ** 2,
                             self.p.unknown_cost)
            extra = np.where(steep & ~sure, self.p.unsure_steep_cost, extra)
            self._trav = (lethal, extra.astype(np.float32))
        return self._trav
