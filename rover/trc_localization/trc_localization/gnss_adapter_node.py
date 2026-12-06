"""GNSS ドライバ（ハード担当の gnss_fix）の出力を、位置推定に渡せる形に整えるノード。

ハード担当の設計資料（TRC2027_Doc）の方針どおり、gnss_fix の次の 2 つだけを読む:
  /gnss/best    sensor_msgs/NavSatFix             各測位周期の有効な位置解（Fix・Float・単独）
  /diagnostics  diagnostic_msgs/DiagnosticArray   受信機の状態。fix_mode（no_fix / gnss / rtk_float /
                                                  rtk_fixed / clas_fixed）で RTK Fix と Float を分ける（1 Hz）
（測位の状態ごとに分けた /gnss・/gnss/fix・/gnss/clas は読まない）
次を出す:
  /gnss/checked  sensor_msgs/NavSatFix  有効な測位だけ。位置推定（navsat_transform・向きの初期化）はこれを使う
  /gnss/quality  std_msgs/UInt8         GGA の Fix quality と同じ番号（経路計画・制御履歴・地上局に使う）
                                        0 未測位 / 1 単独 / 2 DGPS・SBAS / 4 RTK Fix / 5 RTK Float

/gnss/best の status は RTK の Fix も Float も GBAS_FIX なので、Fix かどうかは診断の fix_mode で決める。
診断が diag_timeout 秒来ていないときは、控えめに Float とみなす。

整えること:
  - 精度（共分散）が不明（COVARIANCE_TYPE_UNKNOWN や 0）のときは、測位の種類に応じた控えめな値で埋める。
    0 のまま EKF に入れると「完全に正確」と扱われ、単独測位でも RTK と同じように信じてしまう。
    向きの初期化も「精度 5 cm 以下 = RTK」で判定しているので、単独測位を RTK と取り違える
  - 精度が小さすぎる値（min_sigma 未満）は min_sigma にする（受信機が楽観的すぎるときの保険）
  - frame_id を URDF のアンテナ座標系（gnss_link）にそろえる
"""

import math

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import UInt8

from trc_localization.gnss_status import (QUALITY_DGPS, QUALITY_NONE, QUALITY_RTK_FIX, QUALITY_RTK_FLOAT,
                                          QUALITY_SINGLE, find_receiver_status, quality_of)

# 精度が不明なときに使う水平の 1σ [m]（gnss_fix の GGA だけのとき、など）。上下はこの 2 倍
UNKNOWN_SIGMA = {QUALITY_RTK_FIX: 0.05, QUALITY_RTK_FLOAT: 0.5, QUALITY_DGPS: 1.5, QUALITY_SINGLE: 3.0}


def covariance_ok(msg: NavSatFix) -> bool:
    if msg.position_covariance_type == NavSatFix.COVARIANCE_TYPE_UNKNOWN:
        return False
    c = msg.position_covariance
    return all(math.isfinite(c[i]) and c[i] > 0.0 for i in (0, 4, 8))


def checked_covariance(msg: NavSatFix, quality: int, min_sigma: float):
    """位置推定に渡す (共分散 9 要素, 種類, 埋めたか) を返す。"""
    if not covariance_ok(msg):
        s = UNKNOWN_SIGMA.get(quality, UNKNOWN_SIGMA[QUALITY_SINGLE])
        cov = [s * s, 0.0, 0.0, 0.0, s * s, 0.0, 0.0, 0.0, 4.0 * s * s]
        return cov, NavSatFix.COVARIANCE_TYPE_APPROXIMATED, True
    cov = list(msg.position_covariance)
    floor = min_sigma * min_sigma
    for i, f in ((0, 1.0), (4, 1.0), (8, 4.0)):
        cov[i] = max(cov[i], f * floor)
    return cov, msg.position_covariance_type, False


class GnssAdapter(Node):

    def __init__(self):
        super().__init__('gnss_adapter')
        self.frame_id = self.declare_parameter('frame_id', 'gnss_link').value
        self.min_sigma = float(self.declare_parameter('min_sigma', 0.01).value)
        self.diag_timeout = float(self.declare_parameter('diag_timeout', 3.0).value)
        self.fix_pub = self.create_publisher(NavSatFix, 'gnss/checked', 10)
        self.quality_pub = self.create_publisher(UInt8, 'gnss/quality', 10)
        self.create_subscription(NavSatFix, 'gnss/best', self.on_fix, 10)
        self.create_subscription(DiagnosticArray, '/diagnostics', self.on_diag, 10)
        self.fix_mode = None              # 診断の fix_mode
        self.fix_mode_time = None
        self.filled = 0
        self.last_quality = None

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def current_fix_mode(self):
        if self.fix_mode_time is None or self.now_s() - self.fix_mode_time > self.diag_timeout:
            return None
        return self.fix_mode

    def on_diag(self, msg: DiagnosticArray):
        found = find_receiver_status(msg)
        if found is None:
            return
        self.fix_mode = found.get('fix_mode')
        self.fix_mode_time = self.now_s()
        if self.fix_mode == 'no_fix':           # 未測位のときは /gnss/best が来ないので、ここで 0 を出す
            self.publish_quality(QUALITY_NONE, self.fix_mode)

    def publish_quality(self, quality: int, fix_mode):
        self.quality_pub.publish(UInt8(data=quality))
        if quality != self.last_quality:
            names = {0: '未測位', 1: '単独測位', 2: 'DGPS/SBAS', 4: 'RTK Fix', 5: 'RTK Float'}
            via = '（CLAS）' if fix_mode == 'clas_fixed' else ''
            self.get_logger().info(f'GNSS: {names.get(quality, quality)}{via}')
            self.last_quality = quality

    def on_fix(self, msg: NavSatFix):
        fix_mode = self.current_fix_mode()
        quality = quality_of(fix_mode, msg.status.status)
        if not (math.isfinite(msg.latitude) and math.isfinite(msg.longitude)):
            quality = QUALITY_NONE
        self.publish_quality(quality, fix_mode)
        if quality == QUALITY_NONE:
            return
        out = NavSatFix()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.frame_id
        out.status = msg.status
        out.latitude, out.longitude = msg.latitude, msg.longitude
        out.altitude = msg.altitude if math.isfinite(msg.altitude) else 0.0
        cov, kind, filled = checked_covariance(msg, quality, self.min_sigma)
        out.position_covariance = cov
        out.position_covariance_type = kind
        if filled:
            self.filled += 1
            self.get_logger().warn(
                f'GNSS の精度が不明なので {math.sqrt(cov[0]):.2f} m とみなしました（累計 {self.filled} 回）',
                throttle_duration_sec=10.0)
        self.fix_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = GnssAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
