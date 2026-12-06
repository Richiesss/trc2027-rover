"""位置推定の結果を、ハード担当の設計資料の /localization/pose の形で出す。

/odometry/global（nav_msgs/Odometry）の位置・向きと共分散を、そのまま
geometry_msgs/PoseWithCovarianceStamped（frame_id = map）にする。車体状態の集約（telemetry_node）などが使う。

入力:  odometry           nav_msgs/Odometry（launch で /odometry/global につなぐ）
出力:  pose               geometry_msgs/PoseWithCovarianceStamped（launch で /localization/pose につなぐ）
"""

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class LocalizationPose(Node):

    def __init__(self):
        super().__init__('localization_pose')
        self.pub = self.create_publisher(PoseWithCovarianceStamped, 'pose', 10)
        self.create_subscription(Odometry, 'odometry', self.on_odom, 10)

    def on_odom(self, msg: Odometry):
        out = PoseWithCovarianceStamped()
        out.header = msg.header
        out.pose = msg.pose
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = LocalizationPose()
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
