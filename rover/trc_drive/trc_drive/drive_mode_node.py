"""走行モード管理：ゲームパッドのボタンと途絶から走行モード（AUTO / TELEOP / STOP）を決めて出す。

決まりは command_logic.ModeManager（ボタンを押した瞬間に切り替え、STOP 優先、TELEOP 中に
ゲームパッドが joy_timeout 秒来なければ STOP）。

入力:  /joy                sensor_msgs/Joy（joy_node）
       /drive/mode_request std_msgs/String（auto / teleop / stop。地上局のコマンドや試験から切り替える）
出力:  /drive/mode         trc_msgs/DriveMode（変わったときすぐ ＋ 1 秒ごと、TRANSIENT_LOCAL）
"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Joy
from std_msgs.msg import String
from trc_msgs.msg import DriveMode

from trc_drive import command_logic as cl


class DriveModeNode(Node):

    def __init__(self):
        super().__init__('drive_mode')
        initial = cl.parse_mode(self.declare_parameter('initial_mode', 'stop').value)
        buttons = cl.ModeButtons(
            auto=int(self.declare_parameter('button_auto', -1).value),
            teleop=int(self.declare_parameter('button_teleop', -1).value),
            stop=int(self.declare_parameter('button_stop', -1).value))
        joy_timeout = float(self.declare_parameter('joy_timeout', 0.5).value)
        self.logic = cl.ModeManager(initial, buttons, joy_timeout)
        self.pub = self.create_publisher(DriveMode, '/drive/mode',
                                         QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Joy, '/joy', self.on_joy, 10)
        self.create_subscription(String, '/drive/mode_request', self.on_request, 10)
        self.create_timer(0.1, self.on_timer)
        self.create_timer(1.0, self.publish)
        self.get_logger().info(f'走行モード: {cl.NAMES[initial]} で始めます'
                               f'（ゲームパッドが {joy_timeout:.1f} 秒途絶えたら、手動操作中は止める）')
        self.publish()

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def changed(self):
        self.get_logger().info(f'走行モード → {cl.NAMES[self.logic.mode]}（{self.logic.reason}）')
        self.publish()

    def on_joy(self, msg: Joy):
        if self.logic.on_joy(list(msg.buttons), self.now_s()):
            self.changed()

    def on_request(self, msg: String):
        try:
            mode = cl.parse_mode(msg.data)
        except ValueError as e:
            self.get_logger().warn(str(e))
            return
        if self.logic.set_mode(mode, '/drive/mode_request'):
            self.changed()

    def on_timer(self):
        if self.logic.update(self.now_s()):
            self.get_logger().warn(f'走行モード → {cl.NAMES[self.logic.mode]}（{self.logic.reason}）')
            self.publish()

    def publish(self):
        msg = DriveMode()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.mode = self.logic.mode
        msg.reason = self.logic.reason
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = DriveModeNode()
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
