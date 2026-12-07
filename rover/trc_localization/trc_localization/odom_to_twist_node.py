"""LiDAR オドメトリ（位置だけ）から、ローバー基準の速度（twist）を作るノード。

KISS-ICP は位置（pose）しか出さない。これを EKF に「位置の差分」（differential）として入れると、
map 側の EKF（ekf_map）は差分を自分の出す map→odom で回してから使うので、一度向きがずれると
ずれが自分自身を増やしてしまう（シミュレーションで向きが 100° 以上ずれた）。
robot_localization の推奨どおり、速度（ローバー基準の前後・左右・回転）にして入れる。

あわせて、ありえない速さ（max_speed / max_yaw_rate 超え）の値は捨てる（点群の合わせ間違いで位置が跳んだとき）。
速度指令と食い違う値（前進の指令なのに後ろへ進んでいる、指令より cmd_margin 以上速い）も、跳んだものとして捨てる。
指令より遅い（止まっている）値は捨てない（砂にはまったことを見つけるのに要る）。

砂地の対策（周りに何もない砂地）:
  点群に手がかり（地面以外の物）がほとんどないと、LiDAR オドメトリは前後・左右の動きを読めず、
  止まっている・跳んだと誤る（シミュレーションで GNSS が 30 秒途切れたとき 9 m ずれた）。
  obstacle_detector が「手がかりが少ない」（lidar_degenerate）と知らせている間は LiDAR オドメトリを使わず、
  速度指令（cmd_vel）×（1 − 空転の割合）を速度として出す。空転の割合は、LiDAR オドメトリが使えるあいだに
  速度指令と実際の速さを比べて覚えておく。
  また、LiDAR オドメトリが jump_count 回以上 jump_window 秒のうちに跳んだら、自分で「不安定」と判断して、
  跳ばなくなって jump_hold 秒たつまで同じように速度指令から速さを出す（平らで物の少ないフィールドで起きた）。

IMU との食い違い（何もない台地の上などで、点群の合わせ間違いが小さく続くとき）:
  跳ぶほどではない合わせ間違いでも、回転の速さが IMU のジャイロと合わなかったり、
  スキッドステアではありえない横向きの速さ（max_lateral 超え）が出たりする。
  間違った速度が EKF に入ると、GNSS の位置と食い違う分を「向きのずれ」で埋めようとして、向きが 10〜40° ずれた。
  そこで、同じ時間の IMU の回転量と max_yaw_mismatch [rad/s] 以上違う値・横向きに速すぎる値も、跳んだものとして捨てる。

車輪のエンコーダ（wheel_odom、base_driver_node の /wheel/odometry）が来ていれば、速度指令の代わりに
車輪の回転から求めた速さを使う（指令より正確：加減速の遅れ・最高速度の頭打ちが入っている）。
空転の割合は「1 − LiDAR オドメトリの速さ / 車輪の速さ」で、本当の空転率になる（wheel_slip に出す）。

入力:  odometry          nav_msgs/Odometry（pose だけ使う）
       wheel_odom        nav_msgs/Odometry（車輪の回転から求めた速さ。なければ速度指令を使う）
       imu               sensor_msgs/Imu（回転の速さ。LiDAR オドメトリの回転と比べる）
       cmd_vel           geometry_msgs/TwistStamped（モータへの最終の速度指令）
       lidar_degenerate  std_msgs/Bool（true の間は速度指令から速度を作る）
出力:  twist        nav_msgs/Odometry（twist だけ有効、child_frame_id は base_frame）
"""

import math

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float64
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def body_velocity(prev, cur):
    """(t, x, y, yaw) の 2 つから、前の姿勢から見た (vx, vy, vyaw) と dt。"""
    t0, x0, y0, a0 = prev
    t1, x1, y1, a1 = cur
    dt = t1 - t0
    if dt <= 0.0:
        return None
    dx, dy = x1 - x0, y1 - y0
    c, s = math.cos(a0), math.sin(a0)
    da = math.atan2(math.sin(a1 - a0), math.cos(a1 - a0))
    return (c * dx + s * dy) / dt, (-s * dx + c * dy) / dt, da / dt, dt


class OdomToTwist(Node):

    def __init__(self):
        super().__init__('odom_to_twist')
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        self.max_speed = float(self.declare_parameter('max_speed', 2.0).value)
        self.max_yaw_rate = float(self.declare_parameter('max_yaw_rate', 2.0).value)
        self.cmd_margin = float(self.declare_parameter('cmd_margin', 0.4).value)   # 指令よりこれ以上速ければ捨てる [m/s]
        self.max_dt = float(self.declare_parameter('max_dt', 1.0).value)
        self.speed_sigma = float(self.declare_parameter('speed_sigma', 0.1).value)        # [m/s]
        self.yaw_rate_sigma = float(self.declare_parameter('yaw_rate_sigma', 0.03).value)  # [rad/s]
        self.prev = None
        self.rejected = 0
        # 手がかりが少ないときの代わり（速度指令から作る速度）
        self.cmd_sigma = float(self.declare_parameter('cmd_speed_sigma', 0.15).value)   # [m/s]
        self.slip = float(self.declare_parameter('slip_initial', 0.15).value)          # 空転の割合（覚えた値）
        self.slip_max = float(self.declare_parameter('slip_max', 0.6).value)
        self.cmd_timeout = float(self.declare_parameter('cmd_timeout', 0.5).value)
        self.cmd = None                                 # (v, w, 受信時刻)
        self.wheel = None                               # (車輪の速さ v, 受信時刻)
        self.degenerate = False
        self.jump_window = float(self.declare_parameter('jump_window', 5.0).value)
        self.jump_count = int(self.declare_parameter('jump_count', 3).value)
        self.jump_hold = float(self.declare_parameter('jump_hold', 5.0).value)
        self.jumps = []                                  # 跳んだ時刻 [s]
        self.unstable_until = 0.0
        # IMU との食い違い
        self.max_yaw_mismatch = float(self.declare_parameter('max_yaw_mismatch', 0.12).value)   # [rad/s]
        self.max_lateral = float(self.declare_parameter('max_lateral', 0.2).value)              # [m/s]
        self.gyro = []                                   # (時刻, 回転の速さ) IMU の履歴
        self.mismatched = 0
        self.frame_id = 'odom'
        self.create_subscription(Imu, 'imu', self.on_imu, 50)
        self.pub = self.create_publisher(Odometry, 'twist', 10)
        self.create_subscription(Odometry, 'odometry', self.on_odom, 20)
        self.create_subscription(TwistStamped, 'cmd_vel', self.on_cmd, 10)
        self.create_subscription(Odometry, 'wheel_odom', self.on_wheel, 20)
        self.slip_pub = self.create_publisher(Float64, 'wheel_slip', 5)
        self.create_subscription(Bool, 'lidar_degenerate', self.on_degenerate, 10)
        self.create_timer(0.1, self.publish_from_cmd)

    def on_imu(self, msg: Imu):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.gyro.append((t, msg.angular_velocity.z))
        if len(self.gyro) > 2000:
            del self.gyro[:1000]

    def imu_yaw_rate(self, t0: float, t1: float):
        """t0〜t1 の IMU の回転の速さの平均（IMU がなければ None）。"""
        vals = [w for t, w in self.gyro if t0 <= t <= t1]
        if len(vals) < 2:
            return None
        return sum(vals) / len(vals)

    def on_cmd(self, msg: TwistStamped):
        self.cmd = (msg.twist.linear.x, msg.twist.angular.z, self.get_clock().now())

    def on_degenerate(self, msg: Bool):
        if msg.data != self.degenerate:
            if msg.data:
                self.get_logger().warn(f'点群に手がかりが少ないので、LiDAR オドメトリの代わりに速度指令から速さを出します'
                                       f'（空転 {self.slip * 100:.0f} % として）')
            else:
                self.get_logger().info('点群の手がかりが戻ったので、LiDAR オドメトリに戻します')
        self.degenerate = msg.data

    def on_wheel(self, msg: Odometry):
        self.wheel = (msg.twist.twist.linear.x, self.get_clock().now())

    def fresh_cmd(self):
        """いまの (前進の速さ, 回転の速さ)。前進は、車輪のエンコーダが来ていればその速さ、なければ速度指令。"""
        now = self.get_clock().now()
        if self.cmd is None or (now - self.cmd[2]).nanoseconds * 1e-9 > self.cmd_timeout:
            v, w = 0.0, 0.0
        else:
            v, w = self.cmd[0], self.cmd[1]
        if self.wheel is not None and (now - self.wheel[1]).nanoseconds * 1e-9 < 0.3:
            v = self.wheel[0]
        return v, w

    def learn_slip(self, vx: float):
        """LiDAR オドメトリが使えるあいだに、速度指令と実際の速さから空転の割合を覚える。"""
        v, w = self.fresh_cmd()
        if v < 0.2 or abs(w) > 0.2:
            return
        slip = 1.0 - vx / v
        if 0.0 <= slip <= self.slip_max:                 # はまっている最中などは覚えない
            self.slip = 0.98 * self.slip + 0.02 * slip
            self.slip_pub.publish(Float64(data=float(self.slip)))

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def use_cmd(self) -> bool:
        """LiDAR オドメトリの代わりに速度指令を使うか（手がかりが少ない、または跳んでばかりいる）。"""
        return self.degenerate or self.now_s() < self.unstable_until

    def on_jump(self):
        now = self.now_s()
        self.jumps = [t for t in self.jumps if t > now - self.jump_window] + [now]
        if len(self.jumps) >= self.jump_count:
            if now >= self.unstable_until:
                self.get_logger().warn(
                    f'LiDAR オドメトリが {self.jump_window:.0f} 秒に {len(self.jumps)} 回跳んだので、しばらく速度指令から'
                    f'速さを出します（空転 {self.slip * 100:.0f} % として）')
            self.unstable_until = now + self.jump_hold

    def publish_from_cmd(self):
        if not self.use_cmd():
            return
        v, _ = self.fresh_cmd()
        out = Odometry()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.frame_id
        out.child_frame_id = self.base_frame
        out.twist.twist.linear.x = v * (1.0 - self.slip)
        cov = [0.0] * 36
        cov[0] = cov[7] = self.cmd_sigma ** 2
        cov[14] = cov[21] = cov[28] = 1e-3
        cov[35] = 1.0
        out.twist.covariance = cov
        self.pub.publish(out)

    def on_odom(self, msg: Odometry):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.pose
        cur = (t, p.position.x, p.position.y, yaw_of(p.orientation))
        prev, self.prev = self.prev, cur
        self.frame_id = msg.header.frame_id
        if prev is None:
            return
        v = body_velocity(prev, cur)
        if v is None:
            return
        vx, vy, w, dt = v
        if dt > self.max_dt:
            return                                     # 間があきすぎた（止まっていた・落ちていた）
        v_cmd, _ = self.fresh_cmd()
        expected = v_cmd * (1.0 - self.slip)
        against = (v_cmd > 0.1 and vx < -0.15) or (v_cmd < -0.1 and vx > 0.15)   # 指令と逆向き
        too_fast = self.cmd is not None and abs(vx) > abs(expected) + self.cmd_margin
        w_imu = self.imu_yaw_rate(prev[0], t)
        mismatch = (w_imu is not None and abs(w - w_imu) > self.max_yaw_mismatch) or abs(vy) > self.max_lateral
        if mismatch:
            self.mismatched += 1
        if math.hypot(vx, vy) > self.max_speed or abs(w) > self.max_yaw_rate or against or too_fast or mismatch:
            self.rejected += 1
            self.get_logger().warn(
                f'LiDAR オドメトリが跳んだので捨てました（{math.hypot(vx, vy):.1f} m/s, '
                f'{math.degrees(w):.0f}°/s、累計 {self.rejected} 回。うち IMU・横向きとの食い違い {self.mismatched} 回）',
                throttle_duration_sec=5.0)
            self.on_jump()
            return
        if self.use_cmd():
            return                                     # 速度指令から速さを出している間は、LiDAR の値は出さない
        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = msg.header.frame_id
        out.child_frame_id = self.base_frame
        out.twist.twist.linear.x, out.twist.twist.linear.y = vx, vy
        out.twist.twist.angular.z = w
        cov = [0.0] * 36
        cov[0] = cov[7] = self.speed_sigma ** 2
        cov[14] = cov[21] = cov[28] = 1e-3
        cov[35] = self.yaw_rate_sigma ** 2
        out.twist.covariance = cov
        self.pub.publish(out)
        self.learn_slip(vx)


def main(args=None):
    rclpy.init(args=args)
    node = OdomToTwist()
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
