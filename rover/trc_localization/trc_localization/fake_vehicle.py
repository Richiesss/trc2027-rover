"""シミュレーター：車体の動き（ROS に依存しない）。

これまでのシミュレーターは、速度指令（前進の速さ v・回転の速さ w）がその瞬間にそのまま車体の動きになっていた。
実機（約 30 kg・スキッドステア＝左右の車輪の速度差で向きを変える）では、次のことが起きる:

  - 加速・減速に時間がかかる（モータの応答の遅れ・重さ）
  - 車輪の最高速度で頭打ちになる。曲がりながら速く走ると、外側の車輪が先に頭打ちになる
  - その場で回る・曲がるとき、車輪が横に滑らないと回れないので、思ったほど回らない
    （スキッドステアの回転の効率 1 / turn_ratio。砂地では 1.3〜2 倍の差が出ることがある）
  - 指令が届いてから動き出すまでに少し遅れる（通信・モータドライバ）

ideal：これまでどおり（指令どおりに動く）。skid：上を入れた動き（既定）。

車輪の速さで考える:
  左 vl = v − w·B/2、右 vr = v + w·B/2（B は左右の車輪の間隔）
  → 最高速度で頭打ち（両方を同じ割合で縮め、曲がり具合は保つ）→ 1 次遅れ（時定数 tau）・加速度の上限
  → 車体の v = (vl + vr)/2、w = (vr − vl)/(B·turn_ratio)
"""

import math
from collections import deque
from dataclasses import dataclass


@dataclass
class VehicleParams:
    model: str = 'skid'           # 'ideal' / 'skid'
    track: float = 0.6            # 左右の車輪の間隔 B [m]
    max_wheel_speed: float = 0.7  # 車輪の最高速度 [m/s]
    tau: float = 0.25             # モータの応答の遅れ（1 次遅れの時定数）[s]
    max_accel: float = 0.6        # 車輪の加速度の上限 [m/s^2]（約 30 kg）
    turn_ratio: float = 1.4       # 回転の効率の逆数（1 なら車輪の速度差どおりに回る）
    delay: float = 0.06           # 指令が届いてから効き始めるまで [s]
    deadband: float = 0.02        # これより遅い車輪の指令は動かない [m/s]（静止摩擦）


class Vehicle:
    def __init__(self, p: VehicleParams = VehicleParams()):
        if p.model not in ('ideal', 'skid'):
            raise ValueError(f'vehicle は ideal か skid: {p.model}')
        self.p = p
        self.vl = 0.0
        self.vr = 0.0
        self.queue = deque()          # (効き始める時刻, v, w)
        self.cmd = (0.0, 0.0)
        self.t = 0.0

    def wheel_targets(self, v: float, w: float):
        p = self.p
        vl, vr = v - w * p.track / 2.0, v + w * p.track / 2.0
        top = max(abs(vl), abs(vr))
        if top > p.max_wheel_speed:                  # 両方を同じ割合で縮める（曲がり具合を保つ）
            k = p.max_wheel_speed / top
            vl, vr = vl * k, vr * k
        if abs(vl) < p.deadband:
            vl = 0.0
        if abs(vr) < p.deadband:
            vr = 0.0
        return vl, vr

    def step(self, v_cmd: float, w_cmd: float, dt: float):
        """速度指令 (v, w) を dt 秒あてて、車体の (v, w) を返す。"""
        p = self.p
        if p.model == 'ideal':
            half = w_cmd * p.track * p.turn_ratio / 2.0
            self.vl, self.vr = v_cmd - half, v_cmd + half
            return v_cmd, w_cmd
        self.t += dt
        self.queue.append((self.t + p.delay, v_cmd, w_cmd))
        while self.queue and self.queue[0][0] <= self.t:
            _, *cmd = self.queue.popleft()
            self.cmd = tuple(cmd)
        return self._advance(*self.wheel_targets(*self.cmd), dt)

    def step_wheels(self, tl: float, tr: float, dt: float):
        """左右の車輪の目標の速さ [m/s]（マイコンが受けた指令）を dt 秒あてて、車体の (v, w) を返す。

        マイコンの速度制御は各輪で完結している想定なので、遅れ・加速度の上限・最高速度はここで入れる。
        """
        p = self.p
        if p.model == 'ideal':
            self.vl, self.vr = tl, tr
            return (tl + tr) / 2.0, (tr - tl) / (p.track * p.turn_ratio)
        self.t += dt
        self.queue.append((self.t + p.delay, tl, tr))
        while self.queue and self.queue[0][0] <= self.t:
            _, *cmd = self.queue.popleft()
            self.cmd = tuple(cmd)
        tl, tr = self.cmd
        top = max(abs(tl), abs(tr))
        if top > p.max_wheel_speed:
            tl, tr = tl * p.max_wheel_speed / top, tr * p.max_wheel_speed / top
        tl = 0.0 if abs(tl) < p.deadband else tl
        tr = 0.0 if abs(tr) < p.deadband else tr
        return self._advance(tl, tr, dt)

    def _advance(self, tl: float, tr: float, dt: float):
        p = self.p
        a = 1.0 - math.exp(-dt / p.tau) if p.tau > 0 else 1.0
        lim = p.max_accel * dt
        self.vl += max(-lim, min(lim, (tl - self.vl) * a))
        self.vr += max(-lim, min(lim, (tr - self.vr) * a))
        v = (self.vl + self.vr) / 2.0
        w = (self.vr - self.vl) / (p.track * p.turn_ratio)
        return v, w
