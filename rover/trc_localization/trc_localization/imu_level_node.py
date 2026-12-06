"""IMU の回転の速さを、水平面での「向きの変わる速さ」に直すノード。

EKF は平面（two_d_mode）で考えていて、IMU の回転の速さの z（車体の上向きの軸まわり）を、そのまま
向きの変わる速さとして使っていた。坂の上で車体が傾いたままその場で回ると、ジャイロの z は cos(傾き) 倍しか
出ないので、向きの変わり方を少なく見積もる。台地のスロープ（〜20°）の上で何度も回ったとき、向きが 20〜30° ずれた
（ジャイロの z だけだと、18° の坂で 1 回転するごとに約 18° ずれる）。

加速度計の読みをならして真上の向きを求め、回転の速さのうち真上の向きの成分を取って、
base_link の Imu（angular_velocity.z だけ有効）として出す。EKF・odom_to_twist はこれを使う。

回転の速さの元（rate_source）:
  imu   L2 内蔵 IMU の 3 軸の回転の速さ（既定）
  gyro  外付けジャイロ（ハード担当の設計資料の /gyro/imu、1 軸）。真上の向きは L2 の加速度計から求め、
        ジャイロの軸と真上のなす角で割り戻す（heading_math.single_axis_yaw_rate）。gyro を受け取るたびに出す

入力:  imu        sensor_msgs/Imu（L2 内蔵 IMU。TF で base_link の向きに直す）
       gyro       sensor_msgs/Imu（rate_source:=gyro のとき。angular_velocity.z だけ使う）
出力:  imu_level  sensor_msgs/Imu（frame_id = base_link。angular_velocity.z = 水平面での向きの変わる速さ）
"""

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Imu
from tf2_ros import Buffer, TransformException, TransformListener

from trc_localization import heading_math as hm


def quaternion_matrix(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class ImuLevel(Node):

    def __init__(self):
        super().__init__('imu_level')
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        self.time_constant = float(self.declare_parameter('time_constant', 0.5).value)   # 加速度のならし [s]
        self.rate_source = self.declare_parameter('rate_source', 'imu').value
        if self.rate_source not in ('imu', 'gyro'):
            raise ValueError(f'rate_source は imu か gyro: {self.rate_source}')
        self.rotations = {}               # frame_id → base_link への回転
        self.gravity = None
        self.last_t = None
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.pub = self.create_publisher(Imu, 'imu_level', 50)
        self.create_subscription(Imu, 'imu', self.on_imu, 100)
        if self.rate_source == 'gyro':
            self.create_subscription(Imu, 'gyro', self.on_gyro, 100)
            self.get_logger().info('向きの変わる速さは外付けジャイロから（真上の向きは L2 の加速度計から）')

    def rotation_of(self, frame_id: str):
        """frame_id → base_link の回転（TF がまだなければ None）。取付は動かないので 1 回だけ調べる。"""
        if frame_id not in self.rotations:
            if frame_id in ('', self.base_frame):
                self.rotations[frame_id] = np.eye(3)
            else:
                try:
                    tf = self.tf.lookup_transform(self.base_frame, frame_id, Time())
                except TransformException:
                    self.get_logger().warn(f'{self.base_frame} → {frame_id} の TF を待っています',
                                           throttle_duration_sec=10.0)
                    return None
                q = tf.transform.rotation
                self.rotations[frame_id] = quaternion_matrix(q.x, q.y, q.z, q.w)
        return self.rotations[frame_id]

    def on_gyro(self, msg: Imu):
        R = self.rotation_of(msg.header.frame_id)
        if R is None:
            return
        axis = R[:, 2]                    # ジャイロの軸（base_link の向きで）
        wz = msg.angular_velocity.z
        if self.gravity is not None:
            rate = hm.single_axis_yaw_rate(wz, axis, self.gravity)
        else:
            rate = float(wz * axis[2])
        var = msg.angular_velocity_covariance[8]
        self.publish(msg.header.stamp, rate, var, self.gravity if self.gravity is not None else np.zeros(3))

    def on_imu(self, msg: Imu):
        R = self.rotation_of(msg.header.frame_id)
        if R is None:
            return
        w = R @ np.array([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z])
        a = R @ np.array([msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z])
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if np.all(np.isfinite(a)) and 5.0 < np.linalg.norm(a) < 15.0:   # 大きく揺れているときは、ならしに使わない
            if self.gravity is None or self.last_t is None:
                self.gravity = a
            else:
                dt = min(max(t - self.last_t, 0.0), 0.5)
                k = dt / (self.time_constant + dt)
                self.gravity = (1.0 - k) * self.gravity + k * a
            self.last_t = t
        if self.rate_source != 'imu':
            return                        # gyro のときは、L2 は真上の向きを求めるのにだけ使う
        rate = hm.level_yaw_rate(w, self.gravity) if self.gravity is not None else float(w[2])
        self.publish(msg.header.stamp, rate, msg.angular_velocity_covariance[8], a)

    def publish(self, stamp, rate: float, var: float, a):
        out = Imu()
        out.header.stamp = stamp
        out.header.frame_id = self.base_frame
        out.orientation_covariance[0] = -1.0          # 向きは出さない
        out.angular_velocity.z = rate
        out.angular_velocity_covariance = [0.0] * 9
        out.angular_velocity_covariance[8] = var if var > 0.0 else 1e-4
        out.angular_velocity_covariance[0] = out.angular_velocity_covariance[4] = 1e3
        out.linear_acceleration.x, out.linear_acceleration.y, out.linear_acceleration.z = (float(v) for v in a)
        out.linear_acceleration_covariance[0] = -1.0
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ImuLevel()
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
