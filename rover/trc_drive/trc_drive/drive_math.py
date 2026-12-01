"""スキッドステア（4 輪・左右の回転差で曲がる）の計算（ROS に依存しない）。

  左右の車輪の速さ [m/s]:  vl = v − w·B·k/2,  vr = v + w·B·k/2
    B: 左右の車輪の間隔 [m]、k: 回りにくさ（turn_ratio）。スキッドステアは曲がるときに車輪が横に滑るので、
    車輪の速度差どおりには回らない（k 倍の速度差が要る）。B·k を「実効的な車輪の間隔」として、実機で測って合わせる。
  車輪の回転の速さ [rad/s] = 車輪の速さ / 車輪の半径

  逆向き（エンコーダ → 車体）:
    v = r·(ωl + ωr)/2,  w = r·(ωr − ωl)/(B·k)
"""

from dataclasses import dataclass


@dataclass
class DriveParams:
    wheel_radius: float = 0.14      # 車輪の半径 [m]（直径 250〜300 mm の真ん中くらい。決まったら合わせる）
    track: float = 0.6              # 左右の車輪の間隔 [m]（未定）
    turn_ratio: float = 1.4         # 回りにくさ k（実機で、その場で 1 回転させて測る）
    max_wheel_speed: float = 0.7    # 車輪の最高速度 [m/s]（モータの最高回転数 × 半径。減速比が決まったら合わせる）


def cmd_to_wheels(v: float, w: float, p: DriveParams):
    """車体の (前進 v [m/s], 回転 w [rad/s]) → 左右の車輪の回転の速さ (ωl, ωr) [rad/s]。

    どちらかが最高速度を超えるときは、両方を同じ割合で縮める（曲がり具合を保つ）。
    """
    half = w * p.track * p.turn_ratio / 2.0
    vl, vr = v - half, v + half
    top = max(abs(vl), abs(vr))
    if top > p.max_wheel_speed > 0.0:
        k = p.max_wheel_speed / top
        vl, vr = vl * k, vr * k
    return vl / p.wheel_radius, vr / p.wheel_radius


def wheels_to_twist(wl: float, wr: float, p: DriveParams):
    """左右の車輪の回転の速さ [rad/s] → 車体の (v [m/s], w [rad/s])（空転は考えない）。"""
    v = p.wheel_radius * (wl + wr) / 2.0
    w = p.wheel_radius * (wr - wl) / (p.track * p.turn_ratio)
    return v, w


def side_speeds(names, velocities):
    """各輪の回転の速さ（JointState の name・velocity）を、左右それぞれの平均にする。

    名前に left / right が入っている輪を左右に分ける（front_left, rear_left など）。どちらかがなければ None。
    """
    left = [v for n, v in zip(names, velocities) if 'left' in n]
    right = [v for n, v in zip(names, velocities) if 'right' in n]
    if not left or not right:
        return None
    return sum(left) / len(left), sum(right) / len(right)
