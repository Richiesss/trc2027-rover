"""シミュレーター：ほかのチームのローバー（動く障害物）。ROS に依存しない。

rovers パラメータ "ax,ay,bx,by,速さ,出発時刻; ..."（map 座標 [m]、[m/s]、[s]）で 1 台ずつ書く。
  - 出発時刻までは a に止まっていて、そのあと a と b の間を行ったり来たりする
  - 速さ 0 なら a に止まったまま（止まっているローバー）
車体は 1.0 m × 0.8 m × 0.6 m の箱。進む向きを前にする。
"""

import math
from dataclasses import dataclass

import numpy as np

LENGTH, WIDTH, HEIGHT = 1.0, 0.8, 0.6


@dataclass
class Rover:
    a: tuple
    b: tuple
    speed: float
    start: float

    def pose(self, t: float):
        """時刻 t [s]（シミュレーター開始から）の (x, y, 向き)（map 座標）。"""
        ax, ay = self.a
        bx, by = self.b
        L = math.hypot(bx - ax, by - ay)
        yaw = math.atan2(by - ay, bx - ax)
        if self.speed <= 0.0 or L < 1e-6 or t <= self.start:
            return ax, ay, yaw
        s = ((t - self.start) * self.speed) % (2.0 * L)     # 行って戻るまでで 2L
        if s <= L:
            f = s / L
            return ax + (bx - ax) * f, ay + (by - ay) * f, yaw
        f = (s - L) / L
        return bx + (ax - bx) * f, by + (ay - by) * f, yaw + math.pi


def parse_rovers(text: str):
    out = []
    for part in (text or '').split(';'):
        part = part.strip()
        if not part:
            continue
        v = [float(x) for x in part.split(',')]
        if len(v) not in (5, 6):
            raise ValueError(f'rovers は "ax,ay,bx,by,速さ[,出発時刻]": {part}')
        out.append(Rover((v[0], v[1]), (v[2], v[3]), v[4], v[5] if len(v) == 6 else 0.0))
    return out


def body_points(rng: np.random.Generator, n: int = 500) -> np.ndarray:
    """車体の表面の点（車体座標、地面 z = 0）。"""
    faces = []
    per = n // 5
    for sx in (-1, 1):                                   # 前後の面
        faces.append(np.c_[np.full(per // 2, sx * LENGTH / 2), rng.uniform(-WIDTH / 2, WIDTH / 2, per // 2),
                           rng.uniform(0.1, HEIGHT, per // 2)])
    for sy in (-1, 1):                                   # 左右の面
        faces.append(np.c_[rng.uniform(-LENGTH / 2, LENGTH / 2, per), np.full(per, sy * WIDTH / 2),
                           rng.uniform(0.1, HEIGHT, per)])
    faces.append(np.c_[rng.uniform(-LENGTH / 2, LENGTH / 2, per), rng.uniform(-WIDTH / 2, WIDTH / 2, per),
                       np.full(per, HEIGHT)])            # 天井
    return np.vstack(faces)


def place(body: np.ndarray, x: float, y: float, yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.c_[x + c * body[:, 0] - s * body[:, 1], y + s * body[:, 0] + c * body[:, 1], body[:, 2]]


def contact_distance() -> float:
    """2 台（同じ大きさ）が触れるとみなす中心どうしの距離。車体を半径 0.5 m の円で近似。"""
    return 1.0
