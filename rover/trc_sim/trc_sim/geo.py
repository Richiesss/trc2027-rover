"""シミュレーター用の座標の計算（緯度経度 ⇄ 平面、向き ⇄ クォータニオン）。

位置推定（trc_localization）にも同じ計算があるが、機能どうしでファイルを共有しないよう、ここに持つ。
"""

import math
from typing import Tuple

EARTH_RADIUS = 6378137.0  # WGS84 長半径 [m]


def latlon_to_local_en(lat0: float, lon0: float, lat: float, lon: float) -> Tuple[float, float]:
    """(lat0, lon0) を原点とした東 [m]・北 [m]。数十 m 以内なら十分な精度の近似。"""
    east = math.radians(lon - lon0) * EARTH_RADIUS * math.cos(math.radians(lat0))
    north = math.radians(lat - lat0) * EARTH_RADIUS
    return east, north


def quaternion_from_yaw(yaw: float) -> Tuple[float, float, float, float]:
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)
