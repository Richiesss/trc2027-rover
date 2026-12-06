"""目標地点（ウェイポイント）へ向かって、障害物をよけながら進む速度指令を出すノード。

入力:
  /odometry/global   nav_msgs/Odometry         いまの位置と向き（map 座標、位置推定の出力）
  /obstacles/static  sensor_msgs/PointCloud2   障害物の点から動く物を除いたもの（base_link 座標、obstacle_detector の出力。
                                               obstacle_topic で変えられる）
  /obstacles/moving  sensor_msgs/PointCloud2   動く物（x, y, vx, vy, radius, id。base_link 座標）
  /goal_pose         geometry_msgs/PoseStamped 新しい目標（map 座標）。Foxglove の 3D パネルの「Publish pose」でも送れる
  /planner/set_waypoints nav_msgs/Path         ウェイポイントの並びをまとめて入れ替える（map 座標、mission_node が使う）
  /terrain/tilt      geometry_msgs/Vector3Stamped 車体の傾き [度]（obstacle_detector が IMU から求める）
  /terrain/points    sensor_msgs/PointCloud2   地形の点（水平に直した base_link 座標）。高さの地図（elevation_map）を作る
  /planner/keep_in   geometry_msgs/PolygonStamped 競技フィールド（map 座標）。この外は地図で「通らない」にする
  /odometry/local    nav_msgs/Odometry         odom 座標の位置（はまったかどうかの判断に使う。GNSS の揺れが入らない）
出力:
  cmd_vel              geometry_msgs/TwistStamped 速度指令（ふつうは /cmd_vel_nav に出し、safety_stop を通す）
  /planner/trajectory  nav_msgs/Path         選んだ指令で進んだときの予測の通り道（base_link）
  /planner/waypoints   nav_msgs/Path         残りのウェイポイント（map）
  /planner/global_path nav_msgs/Path         地図の上で探した、目標までの道筋（map）
  /planner/map         nav_msgs/OccupancyGrid 見つけた障害物を書きためた地図（map、1 Hz。100 障害物・90 通らない・70 穴）

2 段構え:
  1. 見つけた障害物を map 座標の格子地図に書きため、地図の上で目標までの道筋を A* で探す（1 秒ごと）
  2. 道筋の lookahead [m] 先の点を目指して、DWA で目の前の障害物をよけながら進む（10 Hz）

ウェイポイントは map 座標で、原点はスタート地点、x はスタート時の前方、y は左。
  waypoints:="15,0; 15,8"   のように「x,y」を ; で区切って渡す

前に進める候補がないとき（行き止まり）は、同じ向きにその場で回り続けて抜け道を探す。

砂地の対策:
  - 砂にはまる：前進の指令を出しているのに stuck_time 秒でほとんど進まなければ「はまった」とみなし、
    backup_time 秒下がって、はまった所（前方 block_ahead m、半径 block_radius m）を地図で「通らない」にして道を引き直す
  - 傾きすぎ：車体の傾きが tilt_limit 度を超えたら、同じように下がって、その先を「通らない」にする
  - 穴・崖のふち：すぐ目の前（watch_near〜watch_far m）なのに地面が見えないマスは、地図で「穴」として通らない
ほかのチームのローバー（動く物）の対策:
  - 地図には書かない（通ったあとが壁として残らないように）。穴の見張りも、動く物がそばにいる間は数えない
  - DWA で、動く物の数秒先の位置（いまの位置 + 速さ × 時間）とぶつかる候補を捨てる
  - 道を譲る：動く物のせいで前に進めない（止まった物だけなら進める）ときは、その場で回らずに止まって待つ。
    yield_timeout 秒待っても空かなければ、動く物の予測を moving_ignore_time 秒だけ使わずに進む
  - よける：その場に止まっていてもぶつかられそうなら、離れる向きに動く（後ろに下がるのも含む）

目標の 2 m 以内まで来て、目標そのものが障害物に近すぎるとわかったら、そのウェイポイントを飛ばす。

注意：DWA は「いま見えている範囲で、数秒先までの動き」しか考えない。長い壁や袋小路では、
回り込めずに行ったり来たりすることがある（その場合は地図を使った経路計画が必要）。
"""

import bisect
import math
import threading
import time
import traceback
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import PolygonStamped, PoseStamped, Twist, TwistStamped, Vector3Stamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from std_msgs.msg import Bool, UInt8

from trc_navigation import dwa
from trc_navigation import elevation_map as em
from trc_navigation import grid_planner as gp
from trc_navigation import mission as ms


def parse_waypoints(text: str):
    """'15,0; 15,8' → [(15.0, 0.0), (15.0, 8.0)]"""
    out = []
    for part in text.replace('\n', ';').split(';'):
        part = part.strip()
        if not part:
            continue
        x, y = (float(v) for v in part.split(','))
        out.append((x, y))
    return out


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class LocalPlanner(Node):

    def __init__(self):
        super().__init__('local_planner')
        d = dwa.DwaParams()
        dp = lambda name, default: float(self.declare_parameter(name, default).value)  # noqa: E731
        self.p = dwa.DwaParams(
            max_speed=dp('max_speed', d.max_speed),
            max_yaw_rate=dp('max_yaw_rate', d.max_yaw_rate),
            horizon=dp('horizon', d.horizon),
            robot_radius=dp('robot_radius', d.robot_radius),
            safety_margin=dp('safety_margin', d.safety_margin),
            stop_distance=dp('stop_distance', d.stop_distance),
            corridor_width=dp('corridor_width', d.corridor_width),
            front_offset=dp('front_offset', d.front_offset),
        )
        self.goal_tolerance = dp('goal_tolerance', 0.5)
        self.stuck_yaw_rate = dp('stuck_yaw_rate', 0.4)
        self.data_timeout = dp('data_timeout', 1.0)      # 0.5 秒だと、道筋の計算が重いときに一瞬止まった（trc-dev）
        # その場で回り始めたら、前が stop_distance + release_margin まで空き、それが resume_cycles 回続くまで回る
        # （safety_stop / obstacle_detector の解除の余裕と合わせる。合わないと「進む／止まる」を繰り返す）
        self.release_margin = dp('release_margin', 0.3)
        self.resume_cycles = int(self.declare_parameter('resume_cycles', 3).value)
        # その場で回っても spin_timeout 秒抜け道が見つからなければ、少し下がって反対向きに回り直す
        # （random_3 で、台地のスロープの下の隅で 12 分回り続けた）
        self.spin_timeout = dp('spin_timeout', 25.0)
        self.spin_since = None
        self.lookahead = dp('lookahead', 2.0)
        self.map_range = dp('map_range', 12.0)   # 地図に書くのはこの距離までの点（遠いほど向きのずれが効く）
        self.pose_buf = deque(maxlen=300)         # (時刻, x, y, yaw)：点群を測った時刻の位置を求めるため
        self.waypoints = parse_waypoints(self.declare_parameter('waypoints', '').value)
        # --- 砂地の対策 ---
        self.stuck_time = dp('stuck_time', 3.0)          # この秒数で
        self.stuck_expected = dp('stuck_expected', 0.6)  # 指令どおりなら これ以上 [m] 進むはずなのに
        self.stuck_ratio = dp('stuck_ratio', 0.25)       # その割合しか進んでいなければ「はまった」
        self.backup_speed = dp('backup_speed', 0.3)
        self.backup_time = dp('backup_time', 2.5)
        self.block_ahead = dp('block_ahead', 1.0)       # 車体の下にかからないよう、ふちが車体から 0.5 m 離れる
        self.block_radius = dp('block_radius', 0.5)
        self.tilt_limit = dp('tilt_limit', 18.0)
        self.tilt_time = dp('tilt_time', 1.0)        # これだけ続いたら傾きすぎ [s]
        self.tilt_since = None
        self.max_recoveries = int(self.declare_parameter('max_recoveries', 6).value)
        self.watch_near = dp('watch_near', 0.8)
        self.watch_far = dp('watch_far', 1.6)
        self.watch_fov = math.radians(dp('watch_fov_deg', 45.0))
        r = np.arange(self.watch_near, self.watch_far + 1e-6, 0.125)
        a = np.linspace(-self.watch_fov, self.watch_fov, 9)
        rr, aa = np.meshgrid(r, a)
        self.watch_base = np.c_[(rr * np.cos(aa)).ravel(), (rr * np.sin(aa)).ravel()]
        self.progress = deque(maxlen=200)                # (時刻, x, y, 前進の指令 [m/s])
        self.recovery = None                             # 下がっている間：{'until': 時刻}
        self.recoveries = 0                              # いまのウェイポイントで下がった回数
        self.tilt = (0.0, 0.0)
        self.local_pose = None                           # (x, y, 受信時刻)：odom 座標
        self.motor_cmd = None                            # (前進の速さ, 受信時刻)：実際にモータへ行った指令
        self.gnss_quality = (0, None)                    # (品質, 受信時刻)。4 = RTK Fix
        self.skip_time = dp('skip_time', 2.0)            # 目標のそばの障害物がこの秒数続いたら次へ
        self.blocked_goal_steps = 0
        self.last_v = 0.0
        self.grid = gp.ObstacleGrid(gp.GridParams(inflate=self.p.robot_radius + self.p.safety_margin))
        # 高さの地図：見た地形を覚え、急な坂を通らない・ゆるい坂を選ぶ道筋にする
        self.use_elevation = bool(self.declare_parameter('use_elevation', True).value)
        ed = em.ElevationParams()
        self.elev = em.ElevationMap(em.ElevationParams(
            size=self.grid.p.size, resolution=self.grid.p.resolution,
            max_grade=dp('max_grade', ed.max_grade), slope_weight=dp('slope_weight', ed.slope_weight),
            unknown_cost=dp('unknown_cost', ed.unknown_cost)))
        # 高さの地図に使う地形の点の距離。遠くの坂を早めに見つけ、まわり道を減らすため 20 m まで使う。
        # elevation_near より遠い点は傾きの誤差で高さがずれやすいので、(elevation_near / 距離)^2 の重みで軽く書き、
        # ローバーの高さ合わせ（align）には elevation_near までの点だけを使う
        self.elev_range = dp('elevation_range', 20.0)
        self.elev_near = dp('elevation_near', 10.0)
        self.wide_margin = dp('wide_search_margin', 40.0)  # 近くに道がないときに探す範囲 [m]
        self.wide_goal = None
        # 広い範囲の道筋は重い（Jetson で 1 秒以上）ので、毎秒は引き直さず wide_replan_period 秒おきにする。
        # 粗い地図（wide_coarse × wide_coarse マスを 1 マス）で探す。途中がふさがったら、すぐ引き直す
        self.wide_replan_period = dp('wide_replan_period', 5.0)
        self.wide_coarse = int(dp('wide_coarse', 2))
        self.last_wide_plan = 0.0
        self.path = None
        self.path_goal = None
        self.path_failed = False
        self.path_for = None                             # self.path がどの目標への道筋か
        self.replan_requested = False
        self.replan_thread = None
        # --- 動く物 ---
        self.movers = None                               # ((K, 5) map 座標 [x, y, vx, vy, r], 測った時刻 [s], 受信時刻)
        self.yield_range = dp('yield_range', 5.0)        # この距離に動く物がいるときだけ、道を譲る [m]
        self.yield_timeout = dp('yield_timeout', 10.0)
        self.moving_ignore_time = dp('moving_ignore_time', 5.0)
        self.yield_since = None
        self.ignore_movers_until = None
        self.evading = False

        self.pose = None             # (x, y, yaw, 受信時刻)
        self.obstacles = None        # ((M, 2), 受信時刻)
        self.stuck_dir = 0.0
        self.clear_count = 0
        self.safety_stop = False
        self.stuck_log_time = None
        self.done_logged = False

        self.cmd_pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.traj_pub = self.create_publisher(Path, '/planner/trajectory', 5)
        self.wp_pub = self.create_publisher(Path, '/planner/waypoints', 5)
        self.path_pub = self.create_publisher(Path, '/planner/global_path', 5)
        self.map_pub = self.create_publisher(OccupancyGrid, '/planner/map', 1)
        self.create_subscription(Odometry, '/odometry/global', self.on_odom, 10)
        self.create_subscription(PointCloud2, self.declare_parameter('obstacle_topic', '/obstacles/static').value,
                                 self.on_obstacles, 5)
        self.create_subscription(PointCloud2, '/obstacles/moving', self.on_moving, 5)
        self.create_subscription(PointCloud2, '/obstacles/ground', self.on_ground, 5)
        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal, 5)
        self.create_subscription(Bool, '/obstacles/stop', self.on_stop, 10)
        self.create_subscription(Bool, '/estop/active', self.on_estop, 10)
        self.estop = False
        self.create_subscription(Vector3Stamped, '/terrain/tilt', self.on_tilt, 10)
        self.create_subscription(Odometry, '/odometry/local', self.on_local, 10)
        if self.use_elevation:
            self.create_subscription(PointCloud2, '/terrain/points', self.on_terrain, 5)
            self.elev_pub = self.create_publisher(PointCloud2, '/planner/elevation', 1)
        self.create_subscription(PolygonStamped, '/planner/keep_in', self.on_keep_in,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(UInt8, '/gnss/quality',
                                 lambda m: setattr(self, 'gnss_quality', (m.data, self.get_clock().now())), 10)
        # 安全停止を通ったあとの、実際にモータへ行った指令（はまったかどうかは、これで判断する）
        self.create_subscription(TwistStamped, self.declare_parameter('motor_cmd_topic', '/cmd_vel').value,
                                 self.on_motor_cmd, 10)
        self.create_subscription(Path, '/planner/set_waypoints', self.on_set_waypoints,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(0.1, self.step)
        self.create_timer(1.0, self.replan)
        if self.waypoints:
            pts = ', '.join(f'({x:.1f}, {y:.1f})' for x, y in self.waypoints)
            self.get_logger().info(f'ウェイポイント {len(self.waypoints)} 個: {pts}')
        else:
            self.get_logger().info('目標がありません。/goal_pose で目標を送ってください')

    # --- 受信 ---
    def on_odom(self, msg: Odometry):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_of(p.orientation), self.get_clock().now())
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if not self.pose_buf or t > self.pose_buf[-1][0]:
            self.pose_buf.append((t, *self.pose[:3]))

    def pose_at(self, stamp):
        """点群を測った時刻の (x, y, yaw)。古すぎる・新しすぎるときは None。

        点群は処理の分だけ遅れて届くので、受け取ったときの位置を使うと、回っている最中は
        障害物がずれて地図に書かれる（10 m 先で 1 m 以上）。
        """
        t = stamp.sec + stamp.nanosec * 1e-9
        buf = self.pose_buf
        if len(buf) < 2 or t < buf[0][0]:
            return None
        if t >= buf[-1][0]:
            return buf[-1][1:] if t - buf[-1][0] < 0.2 else None
        ts = [b[0] for b in buf]
        i = bisect.bisect_left(ts, t)
        (t0, x0, y0, a0), (t1, x1, y1, a1) = buf[i - 1], buf[i]
        w = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
        da = math.atan2(math.sin(a1 - a0), math.cos(a1 - a0))
        return x0 + w * (x1 - x0), y0 + w * (y1 - y0), a0 + w * da

    def on_obstacles(self, msg: PointCloud2):
        pts = pc2.read_points_numpy(msg, field_names=('x', 'y'), skip_nans=True)
        base = dwa.thin(np.asarray(pts, dtype=float))
        self.obstacles = (base, self.get_clock().now())
        self.last_obstacles_map = None
        pose = self.pose_at(msg.header.stamp)
        near = base[np.hypot(base[:, 0], base[:, 1]) <= self.map_range] if len(base) else base
        if pose is not None and len(near):                # 地図に書きこむ（測った時刻の位置で map 座標に）
            self.last_obstacles_map = self.base_to_map(near, pose)
            self.grid.add(self.last_obstacles_map)

    def on_ground(self, msg: PointCloud2):
        """地面として見えたマスは、地図の障害物の数を減らす（間違って書いた障害物を消す）。"""
        pose = self.pose_at(msg.header.stamp)
        if pose is None:
            return
        pts = pc2.read_points_numpy(msg, field_names=('x', 'y'), skip_nans=True)
        base = dwa.thin(np.asarray(pts, dtype=float), self.grid.p.resolution)
        base = base[np.hypot(base[:, 0], base[:, 1]) <= self.map_range] if len(base) else base
        if len(base):
            self.grid.clear(self.base_to_map(base, pose), getattr(self, 'last_obstacles_map', None))
        # 目の前は地面が見えるはず。ただし動く物がそばにいると、その陰で地面が見えないので数えない（穴と間違える）
        m = self.current_movers()
        if m is None or len(m) == 0 or np.hypot(m[:, 0], m[:, 1]).min() > self.watch_far + 2.0:
            self.grid.watch(self.base_to_map(self.watch_base, pose))

    def on_moving(self, msg: PointCloud2):
        pose = self.pose_at(msg.header.stamp)
        if pose is None:
            return
        if msg.width == 0:
            self.movers = (np.empty((0, 5)), 0.0, self.get_clock().now())
            return
        a = pc2.read_points_numpy(msg, field_names=('x', 'y', 'vx', 'vy', 'radius'))
        a = np.asarray(a, dtype=float).reshape(-1, 5)
        xy = self.base_to_map(a[:, :2], pose)
        c, s = math.cos(pose[2]), math.sin(pose[2])
        v = np.c_[c * a[:, 2] - s * a[:, 3], s * a[:, 2] + c * a[:, 3]]
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.movers = (np.c_[xy, v, a[:, 4]], t, self.get_clock().now())

    def current_movers(self):
        """いまの base_link 座標での動く物 (K, 5)。古い・ないときは None。"""
        if self.movers is None or self.pose is None or self.age(self.movers[2]) > self.data_timeout:
            return None
        m, t, _ = self.movers
        if len(m) == 0:
            return m
        now = self.get_clock().now().nanoseconds * 1e-9
        lag = min(max(now - t, 0.0), 0.5)
        x, y, yaw, _ = self.pose
        pos = dwa.to_base(x, y, yaw, m[:, :2] + m[:, 2:4] * lag)
        c, s = math.cos(yaw), math.sin(yaw)
        v = np.c_[c * m[:, 2] + s * m[:, 3], -s * m[:, 2] + c * m[:, 3]]
        return np.c_[pos, v, m[:, 4]]

    def on_terrain(self, msg: PointCloud2):
        """地形の点を高さの地図に書き足す。ローバーの高さは、地図と照らし合わせて求める。"""
        pose = self.pose_at(msg.header.stamp)
        if pose is None:
            return
        pts = np.asarray(pc2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True), dtype=float)
        if len(pts) == 0:
            return
        r = np.hypot(pts[:, 0], pts[:, 1])
        use = r <= self.elev_range
        pts, r = pts[use], r[use]
        xy = self.base_to_map(pts[:, :2], pose)
        near = r <= self.elev_near
        self.elev.align(xy[near], pts[near, 2])
        weight = np.minimum(1.0, (self.elev_near / np.maximum(r, 1e-3)) ** 2)
        self.elev.add(xy, pts[:, 2], weight)

    def update_terrain(self):
        """高さの地図から、通れないマスと坂の通りにくさを経路計画の地図に渡す。"""
        if not self.use_elevation:
            return
        lethal, extra = self.elev.traversability()
        if self.pose is not None:
            # 車体のまわり（すでにいる所）は通れないにしない。足もとが急でも、そこから出られなくなるため
            i, j = self.grid.to_cell(self.pose[0], self.pose[1])
            k = int(math.ceil(1.0 / self.grid.p.resolution))
            lethal = lethal.copy()
            lethal[max(i - k, 0):i + k + 1, max(j - k, 0):j + k + 1] = False
        self.grid.terrain_lethal = lethal
        self.grid.terrain_extra = extra

    def on_keep_in(self, msg: PolygonStamped):
        poly = [(p.x, p.y) for p in msg.polygon.points]
        if len(poly) < 3:
            return
        if self.pose is not None and not ms.inside_polygon(self.pose[0], self.pose[1], poly):
            self.get_logger().error(f'競技フィールドの外にローバーがいることになるので、フィールドの形を使いません: '
                                    f'{[(round(x, 1), round(y, 1)) for x, y in poly]}')
            return
        g = self.grid
        cx, cy = g.to_xy(np.arange(g.n)[:, None], np.arange(g.n)[None, :])
        outside = ~ms.inside_polygon(cx, cy, poly)
        g.blocked |= outside
        self.get_logger().info(f'競技フィールドの外（{int(outside.sum())} マス）を通らないようにしました')
        self.replan()

    def on_motor_cmd(self, msg: TwistStamped):
        self.motor_cmd = (msg.twist.linear.x, self.get_clock().now())

    def send_cmd(self, cmd: Twist):
        """速度指令を時刻付き（TwistStamped、frame_id = base_link）で出す。"""
        out = TwistStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'base_link'
        out.twist = cmd
        self.cmd_pub.publish(out)

    def on_local(self, msg: Odometry):
        self.local_pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, self.get_clock().now())

    def on_tilt(self, msg: Vector3Stamped):
        self.tilt = (msg.vector.x, msg.vector.y)

    @staticmethod
    def base_to_map(base, pose):
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        return np.c_[x + c * base[:, 0] - s * base[:, 1], y + s * base[:, 0] + c * base[:, 1]]

    def on_set_waypoints(self, msg: Path):
        if msg.header.frame_id not in ('', 'map'):
            self.get_logger().warn(f'ウェイポイントの座標系 {msg.header.frame_id} は使えません（map で送ってください）')
            return
        self.waypoints = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self.done_logged = False
        self.recoveries = 0
        pts = ', '.join(f'({x:.1f}, {y:.1f})' for x, y in self.waypoints)
        self.get_logger().info(f'ウェイポイントを受け取りました（{len(self.waypoints)} 個）: {pts}')
        self.replan()

    def on_estop(self, msg: Bool):
        """緊急停止（マイコンが車輪の目標を 0 にしている）。止まっている間は「はまった」「抜け道を探す」と判断しない。"""
        if msg.data != self.estop:
            self.estop = msg.data
            self.get_logger().warn('緊急停止中です。解除されるまで待ちます' if msg.data else '緊急停止が解除されたので進みます')
            self.reset_motion_state()

    def reset_motion_state(self):
        """はまった判定・その場で回る・下がる、の途中経過を捨てる（緊急停止のあとに、止まっていた分を誤解しない）。"""
        self.progress.clear()
        self.stuck_dir = 0.0
        self.spin_since = None
        self.tilt_since = None
        self.recovery = None
        self.clear_count = 0

    def on_stop(self, msg: Bool):
        self.safety_stop = msg.data

    def on_goal(self, msg: PoseStamped):
        if msg.header.frame_id not in ('', 'map'):
            self.get_logger().warn(f'目標の座標系 {msg.header.frame_id} は使えません（map で送ってください）')
            return
        self.waypoints = [(msg.pose.position.x, msg.pose.position.y)]
        self.done_logged = False
        self.replan()
        self.get_logger().info(f'新しい目標: ({msg.pose.position.x:.1f}, {msg.pose.position.y:.1f})')

    # --- 毎回の計算（10 Hz）---
    def age(self, stamp) -> float:
        return (self.get_clock().now() - stamp).nanoseconds * 1e-9

    def step(self):
        self.publish_waypoints()
        if self.estop:
            self.send_cmd(Twist())
            return
        if not self.waypoints:
            if not self.done_logged and self.pose is not None:
                self.get_logger().info('すべてのウェイポイントに着きました')
                self.done_logged = True
            self.send_cmd(Twist())
            return
        if self.pose is None or self.age(self.pose[3]) > self.data_timeout:
            age = '' if self.pose is None else f'（最後に来てから {self.age(self.pose[3]):.1f} 秒）'
            self.get_logger().warn(f'位置（/odometry/global）が来ていないので止まっています{age}',
                                   throttle_duration_sec=5.0)
            self.send_cmd(Twist())
            return
        if self.obstacles is None or self.age(self.obstacles[1]) > self.data_timeout:
            age = '' if self.obstacles is None else f'（最後に来てから {self.age(self.obstacles[1]):.1f} 秒）'
            self.get_logger().warn(f'障害物（/obstacles/static）が来ていないので止まっています{age}',
                                   throttle_duration_sec=5.0)
            self.send_cmd(Twist())
            return

        x, y, yaw, _ = self.pose
        gx, gy = self.waypoints[0]
        # 道筋は別のスレッドが入れ替えるので、いまの目標への道筋かを確かめて一度に取り出す
        path, path_goal, path_for = self.path, self.path_goal, self.path_for
        if path is None or path_goal is None or path_for != self.waypoints[0]:
            path, path_goal = None, None
        if path_goal is not None:
            gx, gy = path_goal                            # 目標が障害物に近いときは代わりの点
        goal = dwa.to_base(x, y, yaw, np.array([[gx, gy]]))[0]
        if math.hypot(*goal) < self.goal_tolerance:
            self.get_logger().info(f'ウェイポイント ({gx:.1f}, {gy:.1f}) に着きました')
            self.waypoints.pop(0)
            self.recoveries = 0
            self.replan()
            return
        if self.recovery is not None:
            self.run_recovery()
            return
        if self.recoveries > self.max_recoveries:
            self.get_logger().warn(f'ウェイポイント ({gx:.1f}, {gy:.1f}) の手前で {self.recoveries} 回はまったので、'
                                   f'あきらめて次へ進みます')
            self.waypoints.pop(0)
            self.recoveries = 0
            self.replan()
            return

        obs = self.obstacles[0]
        special = self.grid.special_points(x, y, 5.0)        # 「通らない」所と「穴」も DWA に教える
        if len(special):
            # すでに車体の下にあるマスは除く（地図の上だけの印なので、ぶつかるわけではない）。
            # 残すと、どの向きに進んでもぶつかる判定になり、その場で回り続けてしまう
            d = np.hypot(special[:, 0] - x, special[:, 1] - y)
            special = special[d > self.p.robot_radius + 0.1]
        obs_all = np.vstack([obs, dwa.to_base(x, y, yaw, special)]) if len(special) else obs
        # 目標のすぐそばに障害物があるときは次へ進む。ただし一瞬の誤検出（舞う砂・坂の見え方）で
        # チェックポイントを飛ばさないよう、skip_time 秒続いたときだけ
        near = math.hypot(*goal) < 2.0 and len(obs) and \
            np.hypot(obs[:, 0] - goal[0], obs[:, 1] - goal[1]).min() < self.p.robot_radius + self.p.safety_margin
        self.blocked_goal_steps = self.blocked_goal_steps + 1 if near else 0
        if self.blocked_goal_steps >= int(self.skip_time * 10):
            self.blocked_goal_steps = 0
            self.get_logger().warn(f'ウェイポイント ({gx:.1f}, {gy:.1f}) は障害物に近すぎて行けないので、次へ進みます')
            self.waypoints.pop(0)
            self.replan()
            return

        # 目指す点：地図の道筋の lookahead 先（道筋がなければ目標そのもの）
        target = goal
        if path is not None and math.hypot(*goal) > self.lookahead:
            tx, ty = gp.lookahead_point(path, (x, y), self.lookahead)
            target = dwa.to_base(x, y, yaw, np.array([[tx, ty]]))[0]
        movers = self.current_movers()
        now_s = self.get_clock().now().nanoseconds * 1e-9
        if self.ignore_movers_until is not None and now_s < self.ignore_movers_until:
            if movers is not None and len(movers):      # いまの位置にある止まった物として DWA に教える
                a = np.linspace(0.0, 2.0 * math.pi, 12, endpoint=False)
                ring = np.vstack([np.c_[m[0] + m[4] * np.cos(a), m[1] + m[4] * np.sin(a)] for m in movers])
                obs_all = np.vstack([obs_all, ring])
            movers = None
        near_movers = movers is not None and len(movers) > 0 and \
            float(np.hypot(movers[:, 0], movers[:, 1]).min()) < self.yield_range
        # よける：止まっていてもぶつかられそうなら、離れる
        if near_movers and dwa.threat(movers, self.p):
            ev = dwa.evade(obs_all, movers, self.p)
            if not self.evading:
                self.get_logger().warn('ほかのローバーが向かってくるので、よけます')
            self.evading = True
            cmd = Twist()
            cmd.linear.x, cmd.angular.z = ev.v, ev.w
            self.send_cmd(cmd)
            self.publish_trajectory(ev.trajectory)
            self.progress.clear()
            self.stuck_dir = 0.0
            return
        if self.evading:
            self.get_logger().info('ほかのローバーから離れました')
            self.evading = False
        plan = dwa.plan(obs_all, target, self.p, moving=movers if near_movers else None)
        # 道を譲る：動く物がいなければ進めるのに、動く物のせいで進めない（または安全停止がかかった）
        if near_movers and (not plan.feasible or self.safety_stop) and dwa.plan(obs_all, target, self.p).feasible:
            if self.yield_since is None:
                self.yield_since = now_s
                self.get_logger().info('ほかのローバーが通り過ぎるのを待ちます')
            if now_s - self.yield_since < self.yield_timeout:
                self.send_cmd(Twist())
                self.publish_trajectory(np.zeros((0, 3)))
                self.progress.clear()
                self.stuck_dir = 0.0
                return
            self.get_logger().warn(f'{self.yield_timeout:.0f} 秒待っても空かないので、動く物を止まった物として扱って進みます')
            self.ignore_movers_until = now_s + self.moving_ignore_time
            self.yield_since = None
            plan = dwa.plan(obs_all, target, self.p)
        elif self.yield_since is not None:
            self.get_logger().info('空いたので進みます')
            self.yield_since = None
        cmd = Twist()
        if self.stuck_dir == 0.0:
            # ふだん：安全停止がかかっている、または前に進める候補がなければ、その場で回り始める
            if plan.feasible and not self.safety_stop:
                cmd.linear.x, cmd.angular.z = plan.v, plan.w
            else:
                self.stuck_dir = 1.0 if target[1] >= 0.0 else -1.0   # 目指す点のある側へ回る
                self.clear_count = 0
                self.spin_since = now_s
                now = self.get_clock().now()
                if self.stuck_log_time is None or (now - self.stuck_log_time).nanoseconds > 5e9:
                    self.get_logger().info('前に進めないので、その場で回って抜け道を探します')
                    self.stuck_log_time = now
        if self.stuck_dir != 0.0:
            # 回っている間：同じ向きに回り続け、前が余裕をもって空いた状態が続いたら進み始める
            clear = (plan.feasible and not self.safety_stop
                     and not dwa.front_blocked(obs_all, (0.0, 0.0, 0.0), self.p, margin=self.release_margin))
            self.clear_count = self.clear_count + 1 if clear else 0
            if self.clear_count >= self.resume_cycles:
                self.stuck_dir = 0.0
                self.spin_since = None
                self.get_logger().info('抜け道が見つかりました', throttle_duration_sec=5.0)
                cmd.linear.x, cmd.angular.z = plan.v, plan.w
            elif self.spin_since is not None and now_s - self.spin_since > self.spin_timeout:
                # 回り続けても抜け道がない：後ろが空いていれば下がり、反対向きに回り直す
                behind = obs_all[(obs_all[:, 0] < -0.2) & (obs_all[:, 0] > -1.6) & (np.abs(obs_all[:, 1]) < 0.6)] \
                    if len(obs_all) else obs_all
                backup = len(behind) == 0
                # はまった所として通らないにした場所に囲まれて動けないことがある（random_3：スロープの上で
                # 前後 2 か所を通らないにして、その間で回り続けた）。ローバーのすぐまわり（1 m）だけ消してから回り直す
                # （全部消すと、やわらかい砂に何度も入り直した：sand_trap）
                cleared = self.grid.clear_stuck(near=(x, y), radius=1.0)
                self.get_logger().warn(f'{self.spin_timeout:.0f} 秒回っても抜け道がないので、'
                                       + ('すぐまわりの、はまった所として通らないにした場所を消し、' if cleared else '')
                                       + ('少し下がって、' if backup else '') + '反対向きに回り直します')
                self.stuck_dir = -self.stuck_dir
                self.spin_since = now_s
                if backup:
                    self.recovery = {'until': now_s + self.backup_time}
                    self.progress.clear()
                    self.publish_trajectory(np.zeros((0, 3)))
                    return
                cmd.angular.z = self.stuck_dir * self.stuck_yaw_rate
            else:
                cmd.angular.z = self.stuck_dir * self.stuck_yaw_rate
        self.send_cmd(cmd)
        self.publish_trajectory(plan.trajectory)
        self.check_progress(cmd.linear.x, obs_all)

    # --- 砂地の対策：はまった・傾きすぎたら下がる ---
    def check_progress(self, v_cmd: float, obs):
        now = self.get_clock().now().nanoseconds * 1e-9
        # 進んだ距離：RTK Fix のあいだは map 座標（GNSS で cm 単位）で測る（LiDAR オドメトリは物の少ない砂地で
        # 狂うことがある）。RTK でないときは odom 座標で測る（map 座標は単独測位の揺れで引き戻され、誤った）
        rtk = self.gnss_quality[0] == 4 and self.gnss_quality[1] is not None \
            and self.age(self.gnss_quality[1]) < 2.0
        if not rtk and self.local_pose is not None and self.age(self.local_pose[2]) < self.data_timeout:
            x, y = self.local_pose[0], self.local_pose[1]
        else:
            x, y = self.pose[0], self.pose[1]
        # 実際に出た前進の指令。安全停止（別のノード）が前進を止めていることがあるので、自分の指令ではなく
        # モータへ行った指令を見る（ずれると、止められているだけなのに「はまった」と誤る）
        if self.motor_cmd is not None and self.age(self.motor_cmd[1]) < 0.5:
            v_eff = max(min(v_cmd, self.motor_cmd[0]), 0.0)
        else:
            v_eff = 0.0 if self.safety_stop else max(v_cmd, 0.0)
        self.progress.append((now, x, y, v_eff))
        self.last_v = v_eff
        tilt = max(abs(self.tilt[0]), abs(self.tilt[1]))
        # 傾きは IMU の加速度から求めるので、加減速・段差の揺れで一瞬大きく出る（13° のスロープで 18° と出て、
        # 唯一の下り道を通らないにした：random_3）。tilt_time 秒続いたときだけ傾きすぎとする
        if tilt > self.tilt_limit and v_eff > 0.05:
            if self.tilt_since is None:
                self.tilt_since = now
            elif now - self.tilt_since >= self.tilt_time:
                self.tilt_since = None
                self.start_recovery(f'車体が {tilt:.0f}° 傾いた', obs)
                return
        else:
            self.tilt_since = None
        window = [p for p in self.progress if p[0] >= now - self.stuck_time]
        if not window or window[-1][0] - window[0][0] < self.stuck_time - 0.2:
            return
        expected = sum(p[3] for p in window) * 0.1           # 10 Hz
        moved = math.hypot(window[-1][1] - window[0][1], window[-1][2] - window[0][2])
        if expected >= self.stuck_expected and moved < self.stuck_ratio * expected:
            self.start_recovery(f'{self.stuck_time:.0f} 秒で {expected:.1f} m 進むはずが {moved:.2f} m', obs)

    def start_recovery(self, why: str, obs):
        x, y, yaw, _ = self.pose
        bx, by = x + self.block_ahead * math.cos(yaw), y + self.block_ahead * math.sin(yaw)
        self.grid.block(bx, by, self.block_radius)
        behind = obs[(obs[:, 0] < -0.2) & (obs[:, 0] > -1.6) & (np.abs(obs[:, 1]) < 0.6)] if len(obs) else obs
        now = self.get_clock().now().nanoseconds * 1e-9
        backup = len(behind) == 0
        self.recovery = {'until': now + (self.backup_time if backup else 0.0)}
        self.recoveries += 1
        self.get_logger().warn(
            f'砂にはまったようです（{why}）。' + ('下がって、' if backup else '後ろがふさがっているので下がらずに、')
            + f'({bx:.1f}, {by:.1f}) のまわりを通らないようにして道を引き直します（{self.recoveries} 回目）')
        self.progress.clear()
        self.stuck_dir = 0.0

    def run_recovery(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now < self.recovery['until']:
            cmd = Twist()
            cmd.linear.x = -self.backup_speed
            self.send_cmd(cmd)
            return
        self.recovery = None
        self.progress.clear()
        self.replan()

    # --- 地図の上で道筋を探す（1 Hz）---
    def replan(self):
        """道筋の引き直しを頼む。計算は別のスレッドで行う。

        広い範囲（40 m）の A* は Jetson で 1 秒近くかかり、その間 10 Hz の速度指令（step）が止まって
        「位置が来ていない」「障害物が来ていない」で止まっていた（trc-dev、台地へ向かうとき）。
        """
        goal = self.waypoints[0] if self.waypoints else None
        if goal is None or self.path_for != goal:
            self.path, self.path_goal, self.path_for = None, None, None   # 前の目標の道筋は使わない
        self.replan_requested = True
        if self.replan_thread is None or not self.replan_thread.is_alive():
            self.replan_thread = threading.Thread(target=self._replan_worker, daemon=True)
            self.replan_thread.start()

    def _replan_worker(self):
        while self.replan_requested and rclpy.ok():
            self.replan_requested = False
            t0 = time.perf_counter()
            try:
                self._replan_once()
            except Exception:                        # noqa: BLE001
                self.get_logger().error('道筋の計算でエラー:\n' + traceback.format_exc())
            took = time.perf_counter() - t0
            if took > 1.0:
                self.get_logger().info(f'道筋の計算に {took:.1f} 秒かかりました', throttle_duration_sec=30.0)

    def path_blocked(self, path, x, y, ahead: float = 10.0) -> bool:
        """いまの位置から ahead [m] 先までの道筋の上に、ふさがったマス（太らせる前）があるか。"""
        d = np.hypot(path[:, 0] - x, path[:, 1] - y)
        k = int(d.argmin())
        seg = np.hypot(np.diff(path[k:, 0]), np.diff(path[k:, 1]))
        n = int(np.searchsorted(np.concatenate([[0.0], np.cumsum(seg)]), ahead)) + 1
        pts = path[k:k + n]
        occ = self.grid.occupied()
        r = int(math.ceil(self.p.robot_radius / self.grid.p.resolution))
        for px, py in pts:
            i, j = self.grid.to_cell(px, py)
            if occ[max(i - r, 0):i + r + 1, max(j - r, 0):j + r + 1].any():
                return True
        return False

    def _replan_once(self):
        self.update_terrain()
        if self.pose is None or not self.waypoints:
            self.path, self.path_goal, self.path_for = None, None, None
            self.publish_map()
            return
        x, y = self.pose[0], self.pose[1]
        goal = self.waypoints[0]
        wide = self.wide_goal == goal
        now = time.monotonic()
        if wide and self.path is not None and self.path_for == goal \
                and now - self.last_wide_plan < self.wide_replan_period and not self.path_blocked(self.path, x, y):
            self.publish_map()                       # 前の広い範囲の道筋をそのまま使う
            return
        if wide:
            path, path_goal = gp.plan_path_robust(self.grid, (x, y), goal, min_inflate=self.p.robot_radius,
                                                  margin=self.wide_margin, coarse=self.wide_coarse)
            self.last_wide_plan = now
        else:
            path, path_goal = gp.plan_path_robust(self.grid, (x, y), goal, min_inflate=self.p.robot_radius)
        if path is None and not wide:
            # まわり 15 m の中に道がない（急な斜面を大きく回り込む必要がある）ときは、フィールド全体で探す
            path, path_goal = gp.plan_path_robust(self.grid, (x, y), goal, min_inflate=self.p.robot_radius,
                                                  margin=self.wide_margin, coarse=self.wide_coarse)
            self.last_wide_plan = now
            if path is not None:
                self.wide_goal = goal
                self.get_logger().info(f'近くに道がないので、広い範囲で道を探しました（目標 ({goal[0]:.1f}, {goal[1]:.1f})）')
        if not self.waypoints or self.waypoints[0] != goal:
            return                                   # 計算している間に目標が変わった
        self.path, self.path_goal, self.path_for = path, path_goal, goal
        if path is not None and math.hypot(path_goal[0] - goal[0], path_goal[1] - goal[1]) > 0.01:
            self.get_logger().info(f'目標 ({goal[0]:.1f}, {goal[1]:.1f}) は障害物に近いので、'
                                   f'({path_goal[0]:.1f}, {path_goal[1]:.1f}) を目指します',
                                   throttle_duration_sec=10.0)
        if path is None and self.grid.clear_stuck():
            # はまった・傾きすぎた所を「通らない」にしたせいで、道がなくなったのかもしれない（唯一のスロープの上で
            # 傾きすぎると、下りる道がふさがった：random_3）。通らないにした所を消して、次の計算で探し直す
            # （競技フィールドの外は grid.blocked に入っていて、消さない）
            self.get_logger().warn('道筋が見つからないので、はまった所として通らないにした場所を消して探し直します')
        if path is None:
            if not self.path_failed:
                self.get_logger().warn('地図の上で目標までの道筋が見つかりません。目標へまっすぐ向かいます')
            self.path_failed = True
        else:
            if self.path_failed:
                self.get_logger().info('道筋が見つかりました')
            self.path_failed = False
            self.publish_global_path(path)
        self.publish_map()

    # --- 表示 ---
    def publish_global_path(self, points):
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = 'map'
        for px, py in points:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = float(px), float(py)
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.path_pub.publish(path)

    def publish_map(self):
        g = self.grid
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.info.resolution = g.p.resolution
        msg.info.width = msg.info.height = g.n
        msg.info.origin.position.x = msg.info.origin.position.y = g.origin
        msg.info.origin.orientation.w = 1.0
        # OccupancyGrid は行（y）ごとに並べる。ふさがり 100、通らない（はまった所）90、急な坂 80、穴 70、
        # 見えたが少ない 30、坂の通りにくさ 1〜25、それ以外 0
        hits = g.hits.T
        data = np.where(hits >= g.p.hits_to_occupy, 100, np.where(hits > 0, 30, 0)).astype(np.int8)
        if g.terrain_extra is not None:
            known = self.elev.known().T
            slope = np.clip(g.terrain_extra.T / max(self.elev.p.slope_weight, 1e-6) * 25.0, 0, 25)
            data = np.where((data == 0) & known, slope.astype(np.int8), data).astype(np.int8)
        if g.terrain_lethal is not None:
            data = np.where(g.terrain_lethal.T, 80, data).astype(np.int8)
        data = np.where(g.hazard().T, 70, data).astype(np.int8)
        data = np.where((g.blocked | g.stuck).T, 90, data).astype(np.int8)
        msg.data = data.ravel().tolist()
        self.map_pub.publish(msg)
        if self.use_elevation:
            # 高さの地図（見えたマスの中心と高さ。Foxglove で高さの色にすると地形が見える）
            ii, jj = np.nonzero(self.elev.known())
            cx, cy = g.to_xy(ii, jj)
            cloud = np.c_[cx, cy, self.elev.height[ii, jj]].astype(np.float32)
            self.elev_pub.publish(pc2.create_cloud_xyz32(msg.header, cloud))

    def publish_trajectory(self, traj):
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = 'base_link'
        for px, py, pyaw in traj:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = float(px), float(py)
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(pyaw / 2), math.cos(pyaw / 2)
            path.poses.append(ps)
        self.traj_pub.publish(path)

    def publish_waypoints(self):
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = 'map'
        pts = ([(self.pose[0], self.pose[1])] if self.pose else []) + list(self.waypoints)
        for px, py in pts:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = float(px), float(py)
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.wp_pub.publish(path)


def main(args=None):
    rclpy.init(args=args)
    node = LocalPlanner()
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
