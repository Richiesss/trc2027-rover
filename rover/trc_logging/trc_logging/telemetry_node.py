"""車体状態の集約：地上局へ送る状態を 1 本（/telemetry/state）にまとめる。

ハード担当の設計資料（TRC2027_Doc の「テレメトリ」）の構成。MCU ブリッジ（LoRa 用の項目を STM32 へ）と
Wi-Fi 送信ノードがこれを購読する。回線ごとに送る項目と周期は、それぞれの送信ノードで決める。

購読:
  /localization/pose  geometry_msgs/PoseWithCovarianceStamped  推定位置・向き（map 座標）
  /odometry/global    nav_msgs/Odometry           速さ
  /gps/filtered       sensor_msgs/NavSatFix       推定位置（緯度経度）
  /heading/imu        sensor_msgs/Imu             向きが決まったか（heading_init が出し始めたら決まった）
  /drive/mode         trc_msgs/DriveMode          走行モード
  /gnss/quality       std_msgs/UInt8              測位の種類（gnss_adapter）
  /diagnostics        diagnostic_msgs/DiagnosticArray  gnss_fix の受信機の診断（fix_mode・重大度）
  /mission/status     std_msgs/String             ミッションの状態
  /drive/battery      sensor_msgs/BatteryState    電源電圧
  /estop/active       std_msgs/Bool               緊急停止中か
出力:
  /telemetry/state    trc_msgs/RoverState（rate [Hz]、既定 1 Hz）。分からない値は NaN か空
"""

import math

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import BatteryState, Imu, NavSatFix
from std_msgs.msg import Bool, String, UInt8
from trc_msgs.msg import DriveMode, RoverState

NAN = float('nan')
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def find_receiver_status(array):
    """gnss_fix の診断（/diagnostics）から、値に fix_mode がある受信機の診断を探して
    {'fix_mode': ..., 'level': <重大度>} を返す（なければ None）。

    ほかの機能のファイルを import しないよう、ここで読む（トピックの中身だけが約束）。
    """
    for st in array.status:
        values = {kv.key: kv.value for kv in st.values}
        if 'fix_mode' in values:
            level = st.level
            if isinstance(level, (bytes, bytearray)):
                level = level[0] if level else 0
            return {'fix_mode': values['fix_mode'], 'level': int(level)}
    return None


def yaw_from_quaternion(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Telemetry(Node):

    def __init__(self):
        super().__init__('telemetry')
        rate = float(self.declare_parameter('rate', 1.0, ParameterDescriptor(dynamic_typing=True)).value)
        self.pose = None
        self.speed = NAN
        self.fix = None
        self.heading_ready = False
        self.mode = DriveMode.STOP
        self.quality = 0
        self.gnss = None                  # 受信機の診断（fix_mode・level）
        self.mission = ''
        self.voltage = NAN
        self.estop = False
        self.pub = self.create_publisher(RoverState, '/telemetry/state', 10)
        self.create_subscription(PoseWithCovarianceStamped, '/localization/pose',
                                 lambda m: setattr(self, 'pose', m.pose.pose), 10)
        self.create_subscription(Odometry, '/odometry/global', self.on_odom, 10)
        self.create_subscription(NavSatFix, '/gps/filtered', lambda m: setattr(self, 'fix', m), 10)
        self.create_subscription(Imu, '/heading/imu', lambda m: setattr(self, 'heading_ready', True), 10)
        self.create_subscription(DriveMode, '/drive/mode', lambda m: setattr(self, 'mode', m.mode), LATCHED)
        self.create_subscription(UInt8, '/gnss/quality', lambda m: setattr(self, 'quality', m.data), 10)
        self.create_subscription(DiagnosticArray, '/diagnostics', self.on_diag, 10)
        self.create_subscription(String, '/mission/status', lambda m: setattr(self, 'mission', m.data), LATCHED)
        self.create_subscription(BatteryState, '/drive/battery', lambda m: setattr(self, 'voltage', m.voltage), 10)
        self.create_subscription(Bool, '/estop/active', lambda m: setattr(self, 'estop', m.data), 10)
        self.create_timer(1.0 / rate, self.publish)

    def on_odom(self, msg: Odometry):
        v = msg.twist.twist.linear
        self.speed = math.hypot(v.x, v.y)

    def on_diag(self, msg: DiagnosticArray):
        found = find_receiver_status(msg)
        if found is not None:
            self.gnss = found

    def publish(self):
        out = RoverState()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'map'
        out.latitude = self.fix.latitude if self.fix is not None else NAN
        out.longitude = self.fix.longitude if self.fix is not None else NAN
        if self.pose is not None:
            out.map_x, out.map_y = self.pose.position.x, self.pose.position.y
            out.heading = yaw_from_quaternion(self.pose.orientation) if self.heading_ready else NAN
        else:
            out.map_x = out.map_y = out.heading = NAN
        out.speed = self.speed
        out.drive_mode = self.mode
        out.gnss_quality = self.quality
        out.gnss_fix_mode = self.gnss.get('fix_mode', '') if self.gnss else ''
        out.gnss_diag_level = self.gnss['level'] if self.gnss else 3          # 3 = STALE（来ていない）
        out.mission_status = self.mission
        out.battery_voltage = float(self.voltage)
        out.estop_active = self.estop
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = Telemetry()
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
