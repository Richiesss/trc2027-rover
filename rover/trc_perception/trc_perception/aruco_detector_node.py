"""カメラの画像から ArUco マーカー（DICT_7x7_1000）を見つけ、ローバー基準の位置にして出すノード（実機用）。

  ros2 run trc_perception aruco_detector_node --ros-args -p marker_size:=0.15

入力:  /camera/image_raw    sensor_msgs/Image（mono8 / bgr8 / rgb8）
       /camera/camera_info  sensor_msgs/CameraInfo（焦点距離・ゆがみ。カメラの校正で求める）
       TF            base_link → カメラの光学座標系（画像の header.frame_id）
出力:  /aruco/detections  sensor_msgs/PointCloud2（base_link 基準、フィールド x, y, z, id）
       シミュレーター（fake_sensors_node）も同じ形で出す。mission_node が map 座標に直して位置を求める。

処理が重いときは max_rate [Hz] まで間引く（Jetson で全フレームは要らない。マーカーは止まっている）。
"""

import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from tf2_ros import Buffer, TransformListener

from trc_perception import aruco_math as am


def image_to_numpy(msg: Image):
    """cv_bridge を使わずに、よく使う形式の画像を numpy にする。"""
    if msg.encoding == 'mono8':
        return np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width]
    if msg.encoding in ('bgr8', 'rgb8'):
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step // 3, 3)[:, :msg.width]
        return img[:, :, ::-1] if msg.encoding == 'rgb8' else img
    raise ValueError(f'対応していない画像の形式です: {msg.encoding}')


def quat_rotate(q, v):
    """四元数 q = (x, y, z, w) で v を回す。"""
    x, y, z, w = q
    u = np.array([x, y, z])
    v = np.asarray(v, dtype=float)
    return v + 2.0 * np.cross(u, np.cross(u, v) + w * v)


class ArucoDetector(Node):

    def __init__(self):
        super().__init__('aruco_detector')
        self.marker_size = float(self.declare_parameter('marker_size', 0.15).value)   # 黒い枠の一辺 [m]（要確認）
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        self.max_rate = float(self.declare_parameter('max_rate', 5.0).value)
        self.max_range = float(self.declare_parameter('max_range', 15.0).value)       # これより遠い検出は捨てる
        self.K = None
        self.D = None
        self.last = 0.0
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.pub = self.create_publisher(PointCloud2, '/aruco/detections', 10)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 5)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, 2)
        self.seen = set()
        self.get_logger().info(f'ArUco（{am.DICTIONARY}）を探します。マーカーの一辺 {self.marker_size:.3f} m')

    def on_info(self, msg: CameraInfo):
        self.K = np.array(msg.k, dtype=float).reshape(3, 3)
        self.D = np.array(msg.d, dtype=float)

    def on_image(self, msg: Image):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.K is None or t - self.last < 1.0 / self.max_rate:
            return
        self.last = t
        try:
            img = image_to_numpy(msg)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=10.0)
            return
        found = am.detect_markers(img, self.K, self.D, self.marker_size)
        try:
            tf = self.tf.lookup_transform(self.base_frame, msg.header.frame_id, Time())
        except Exception as e:                                   # noqa: BLE001
            self.get_logger().warn(f'{self.base_frame} → {msg.header.frame_id} の TF がありません: {e}',
                                   throttle_duration_sec=10.0)
            return
        tr, rq = tf.transform.translation, tf.transform.rotation
        q = (rq.x, rq.y, rq.z, rq.w)
        rows = []
        for mid, x, y, z in found:
            if math.sqrt(x * x + y * y + z * z) > self.max_range:
                continue
            p = quat_rotate(q, (x, y, z)) + np.array([tr.x, tr.y, tr.z])
            rows.append((p[0], p[1], p[2], float(mid)))
            if mid not in self.seen:
                self.seen.add(mid)
                self.get_logger().info(f'マーカー ID {mid} が写りました（{p[0]:.1f} m 前、{p[1]:.1f} m 左）')
        data = np.array(rows, dtype=np.float32).reshape(-1, 4)
        out = PointCloud2()
        out.header.stamp, out.header.frame_id = msg.header.stamp, self.base_frame
        out.height, out.width = 1, len(data)
        out.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, n in enumerate(('x', 'y', 'z', 'id'))]
        out.is_bigendian, out.point_step, out.row_step, out.is_dense = False, 16, 16 * len(data), True
        out.data = data.tobytes()
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ArucoDetector()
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
