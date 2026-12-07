"""駆動指令の選択：走行モードに応じて、自律・手動の速度指令のどちらかを /cmd_vel に出す。

  AUTO   → /cmd_vel_auto（安全停止を通った自律走行の指令）
  TELEOP → /cmd_vel_teleop（ゲームパッドの指令）
  STOP、モードが分からない、選んだ指令が timeout 秒来ていない → ゼロ速度

/cmd_vel の送り手はこのノードだけにする（ハード担当の設計資料の方針）。
選んだ指令は届いたらすぐ出す（遅れを足さない）。止めるときは rate [Hz] でゼロ速度を出し続ける。

入力:  /drive/mode       trc_msgs/DriveMode
       /cmd_vel_auto     geometry_msgs/TwistStamped
       /cmd_vel_teleop   geometry_msgs/TwistStamped
出力:  /cmd_vel          geometry_msgs/TwistStamped（frame_id = base_link）
"""

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from trc_msgs.msg import DriveMode

from trc_drive import command_logic as cl


class CmdSelector(Node):

    def __init__(self):
        super().__init__('cmd_selector')
        self.timeout = float(self.declare_parameter('timeout', 0.5).value)
        rate = float(self.declare_parameter('rate', 10.0).value)
        self.mode = None
        self.last = {'auto': None, 'teleop': None}       # 最後に届いた時刻
        self.source = None                                # いま使っている指令（ログ用）
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.create_subscription(DriveMode, '/drive/mode', self.on_mode,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(TwistStamped, '/cmd_vel_auto', lambda m: self.on_cmd('auto', m), 10)
        self.create_subscription(TwistStamped, '/cmd_vel_teleop', lambda m: self.on_cmd('teleop', m), 10)
        self.create_timer(1.0 / rate, self.on_timer)

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def age(self, name):
        t = self.last[name]
        return None if t is None else self.now_s() - t

    def selected(self):
        source = cl.select_source(self.mode, self.age('auto'), self.age('teleop'), self.timeout)
        if source != self.source:
            if source is None:
                why = '走行モードが STOP' if self.mode == cl.STOP else \
                      '走行モードが来ていない' if self.mode is None else '指令が来ていない'
                self.get_logger().info(f'駆動指令: 止める（{why}）')
            else:
                self.get_logger().info(f'駆動指令: {source} の指令を使います')
            self.source = source
        return source

    def on_mode(self, msg: DriveMode):
        self.mode = msg.mode
        self.selected()

    def on_cmd(self, name: str, msg: TwistStamped):
        self.last[name] = self.now_s()
        if self.selected() == name:
            self.send(msg.twist)

    def on_timer(self):
        if self.selected() is None:
            self.send(None)

    def send(self, twist):
        out = TwistStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'base_link'
        if twist is not None:
            out.twist = twist
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = CmdSelector()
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
