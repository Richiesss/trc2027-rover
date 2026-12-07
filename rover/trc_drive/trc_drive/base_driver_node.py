"""Jetson 側の駆動ノード：速度指令 → 左右の車輪の目標速度、車輪のエンコーダ → 車輪オドメトリ。

ハード担当の設計資料（TRC2027_Doc）の「MCU ブリッジ」の Jetson 側の半分。/cmd_vel を受け取り、/wheel/odometry を出す。
もう半分（マイコンとの通信ノード、未作成）とは /wheel/command・/wheel/state でつなぐ。

構成（ハード担当と決めた分担）:
  Jetson（このノード）: /cmd_vel を左右の車輪の目標の回転の速さに直して、マイコン（または RoboClaw）へ送る。
                         指令が timeout 秒（0.5 s）来なければ 0 を送る。
  マイコン以下          : 各輪の速度のフィードバック制御、通信が途切れたときの停止、緊急停止（目標を 0 にする）。
                         各輪のエンコーダ・回転の速さ・電流・電源電圧・緊急停止中かどうかを返す。
  シミュレーターでは fake_sensors_node（drive_input:=wheels）がマイコンの代わりをする。
  実機では、マイコンとの通信ノード（UART など。未作成）が /wheel/command を受けて /wheel/state などを返す。

入力:  /cmd_vel        geometry_msgs/TwistStamped（駆動指令の選択 cmd_selector_node が選んだ最終の指令）
       /wheel/state    sensor_msgs/JointState（各輪。name に left / right。position [rad]・velocity [rad/s]・effort [A]）
出力:  /wheel/command  sensor_msgs/JointState（name = [left, right]、velocity [rad/s]）rate [Hz] で送り続ける
       /wheel/odometry nav_msgs/Odometry（車輪の回転から求めた車体の速さ。twist だけ。空転すると多めに出る）
"""

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

from trc_drive import drive_math as dm


class BaseDriver(Node):

    def __init__(self):
        super().__init__('base_driver')
        d = dm.DriveParams()

        def num(name, default):
            return float(self.declare_parameter(name, default).value)
        self.p = dm.DriveParams(wheel_radius=num('wheel_radius', d.wheel_radius), track=num('track', d.track),
                                turn_ratio=num('turn_ratio', d.turn_ratio),
                                max_wheel_speed=num('max_wheel_speed', d.max_wheel_speed))
        self.timeout = num('timeout', 0.5)               # 指令がこれだけ来なければ止める [s]
        self.rate = num('rate', 20.0)
        # 試験用：Jetson が固まったつもりで、この秒数のあと何も送らなくなる（-1 で使わない）。マイコン側の停止を試す
        self.freeze_at = num('freeze_at', -1.0)
        # 車輪オドメトリの速さの誤差：一定の分 + 速さに比例する分（砂地の空転で多めに出る分を見込む）
        self.v_sigma0 = num('v_sigma0', 0.05)
        self.v_sigma_ratio = num('v_sigma_ratio', 0.25)
        self.cmd = (0.0, 0.0)
        self.cmd_time = None
        self.start = self.now_s()
        self.frozen = False
        self.cmd_pub = self.create_publisher(JointState, '/wheel/command', 10)
        self.odom_pub = self.create_publisher(Odometry, '/wheel/odometry', 20)
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(JointState, '/wheel/state', self.on_state, 20)
        self.create_timer(1.0 / self.rate, self.tick)
        self.get_logger().info(
            f'駆動: 車輪の半径 {self.p.wheel_radius:.3f} m、左右の間隔 {self.p.track:.2f} m、回りにくさ {self.p.turn_ratio:.2f}、'
            f'指令が {self.timeout:.1f} 秒来なければ止める')

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd(self, msg: TwistStamped):
        self.cmd = (msg.twist.linear.x, msg.twist.angular.z)
        self.cmd_time = self.now_s()

    def tick(self):
        now = self.now_s()
        if self.freeze_at >= 0.0 and now - self.start > self.freeze_at:
            if not self.frozen:
                self.frozen = True
                self.get_logger().warn('【試験】Jetson が固まったつもりで、車輪の指令を送るのをやめます')
            return
        if self.cmd_time is None or now - self.cmd_time > self.timeout:
            v, w = 0.0, 0.0                              # 指令が途切れたら止める
        else:
            v, w = self.cmd
        wl, wr = dm.cmd_to_wheels(v, w, self.p)
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['left', 'right']
        msg.velocity = [float(wl), float(wr)]
        self.cmd_pub.publish(msg)

    def on_state(self, msg: JointState):
        sides = dm.side_speeds(list(msg.name), list(msg.velocity))
        if sides is None:
            self.get_logger().warn('/wheel/state に左右の車輪がありません（name に left / right）', throttle_duration_sec=10.0)
            return
        v, w = dm.wheels_to_twist(*sides, self.p)
        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'odom'
        out.child_frame_id = 'base_link'
        out.twist.twist.linear.x = v
        out.twist.twist.angular.z = w
        cov = [0.0] * 36
        cov[0] = (self.v_sigma0 + self.v_sigma_ratio * abs(v)) ** 2
        cov[7] = 0.05 ** 2                               # 横向き：スキッドステアなのでほぼ 0
        cov[14] = cov[21] = cov[28] = 1e3
        cov[35] = 0.3 ** 2                               # 回転：横滑りで当てにならない（EKF では使わない）
        out.twist.covariance = cov
        out.pose.covariance[0] = -1.0
        self.odom_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = BaseDriver()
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
