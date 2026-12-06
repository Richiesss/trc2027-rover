"""シミュレーター：GNSS（RTK / CLAS の Fix）の誤差のでき方。ROS に依存しない。

実物（ZED-F9P + CLAS、2026/11/29 に大塚さんが屋外で止めたまま記録した 3 本）の誤差は、
「毎回でたらめにずれる」のではなく、「数 cm の幅の中をゆっくりさまよう」ずれ方だった:

  | | 水平（東西・南北） | 上下 |
  | --- | --- | --- |
  | ずれの大きさ（標準偏差） | 0.7〜1.6 cm | 1.7〜2.8 cm |
  | ずれが入れ替わるまでの時間（自己相関が 1/e になるまで） | 8〜46 秒（ふつう 10〜20 秒） | 11〜18 秒 |
  | 1 回ごとの細かい揺れ | 約 0.25 cm | 約 0.25 cm |
  | 受信機が申告する誤差（共分散） | 2.3〜2.8 cm | 4.3〜5.0 cm |

ゆっくりさまようずれは、続けて何回測っても平均で消えない（位置推定でならせない）。
これを「1 次のガウス・マルコフ過程」（ゆっくり元に戻る酔歩）で真似る。
"""

import math
import random
from dataclasses import dataclass


@dataclass
class GnssNoiseParams:
    walk_sigma: float = 0.013       # 水平のさまようずれの大きさ [m]（各軸）
    walk_tau: float = 15.0          # 　　　　〃　　　　　入れ替わるまでの時間 [s]
    up_sigma: float = 0.023         # 上下のさまようずれ [m]
    up_tau: float = 13.0
    white_sigma: float = 0.0025     # 1 回ごとの細かい揺れ [m]
    report_h: float = 0.025         # 申告する誤差（共分散の標準偏差）水平 [m]
    report_up: float = 0.046        # 　　　〃　　　　上下 [m]


class GaussMarkov:
    """1 次のガウス・マルコフ過程（ゆっくり 0 に戻りながら、さまよう）。止まった状態での標準偏差が sigma。"""

    def __init__(self, sigma: float, tau: float, rng: random.Random):
        self.sigma, self.tau, self.rng = sigma, tau, rng
        self.x = rng.gauss(0.0, sigma)

    def step(self, dt: float) -> float:
        a = math.exp(-dt / self.tau) if self.tau > 0 else 0.0
        self.x = a * self.x + math.sqrt(max(0.0, 1.0 - a * a)) * self.sigma * self.rng.gauss(0.0, 1.0)
        return self.x


class FixedNoise:
    """RTK / CLAS の Fix のときの誤差 (東, 北, 上) [m] を、呼ぶたびに dt 秒進めて返す。"""

    def __init__(self, p: GnssNoiseParams = GnssNoiseParams(), seed: int = None):
        self.p = p
        self.rng = random.Random(seed)
        self.e = GaussMarkov(p.walk_sigma, p.walk_tau, self.rng)
        self.n = GaussMarkov(p.walk_sigma, p.walk_tau, self.rng)
        self.u = GaussMarkov(p.up_sigma, p.up_tau, self.rng)

    def step(self, dt: float):
        w = self.p.white_sigma
        g = self.rng.gauss
        return (self.e.step(dt) + g(0.0, w), self.n.step(dt) + g(0.0, w), self.u.step(dt) + g(0.0, w))

    def covariance(self):
        h, u = self.p.report_h ** 2, self.p.report_up ** 2
        return [h, 0.0, 0.0, 0.0, h, 0.0, 0.0, 0.0, u]
