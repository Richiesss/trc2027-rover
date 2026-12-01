"""自律ミッション：緯度・経度で書いたチェックポイントや地点を、経路計画のウェイポイントにして順に回る。

  ros2 run trc_navigation mission_node --ros-args -p mission_file:=~/trc2027/missions/day1.yaml

ミッションファイルの書き方は trc_navigation/mission.py を参照（対応表の csv も読める）。

流れ:
  1. スタート直後は、まっすぐ init_distance [m] 進む（向きの初期化 heading_init が RTK で 3 m 走るのを待つ）
  2. 向きが決まったら、navsat_transform の fromLL サービスで、すべての緯度・経度を map 座標に直す
     （位置推定と同じ変換を使うので、GNSS と同じ座標系でずれない）
  3. チェックポイントは「手前の点」と「奥の点」に、地点はそのままウェイポイントにして、経路計画に渡す
  4. 進み具合を /mission/status に出す。最後のウェイポイントに着いたら「ミッション完了」

位置の分からないマーカー（search）:
  位置の分かっているステップを続けて 1 つの区間として送り、探すステップに来たら、おおよその領域を渦巻きに回る
  （領域がなければフィールド全体を往復する）。カメラの検出（/aruco/detections）を map 座標に直してため、
  探している ID の位置が分かったら、すぐ横切り（ゴールなら standoff 手前へ）に行く。
  途中の区間で先に見つけていれば、探さずにそのまま向かう。見つからなければあきらめて次へ
  （ゴールにおおよその領域があれば、その中心へ。10 m 以内なら得点になる）。

入力（ほかに）:
  /aruco/detections       sensor_msgs/PointCloud2    カメラで見つけたマーカー（base_link 基準の x, y, z と id）

出力:
  /planner/set_waypoints  nav_msgs/Path              経路計画（local_planner_node）へのウェイポイント（map）
  /mission/status         std_msgs/String            いまの状態（制御履歴・画面用）
  /mission/markers        visualization_msgs/MarkerArray  チェックポイントの線分・マーカー・ウェイポイント（Foxglove 用）
"""

import math
import traceback
import os
from collections import deque

import numpy as np

import rclpy
from geographic_msgs.msg import GeoPoint
from geometry_msgs.msg import Point32, PolygonStamped, PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from robot_localization.srv import FromLL
from sensor_msgs.msg import Imu, PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray

from trc_navigation import marker_map as mm
from trc_navigation import mission as ms


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MissionNode(Node):

    def __init__(self):
        super().__init__('mission')
        path = os.path.expanduser(self.declare_parameter('mission_file', '').value)
        self.init_distance = float(self.declare_parameter('init_distance', 4.0).value)
        body_length = float(self.declare_parameter('body_length', 1.2).value)    # 規定の上限 1.2 m
        self.before = float(self.declare_parameter('before_distance', 2.0).value)
        # 奥の点：機体の半分 + 経路計画が「着いた」とみなす距離 + 位置の誤差の分だけ線分から先
        self.after = float(self.declare_parameter('after_distance', body_length / 2.0 + 1.0).value)
        self.min_gap = float(self.declare_parameter('min_gap', 1.6).value)      # マーカー間がこれより狭いと警告
        # マーカーを探すとき
        self.max_marker_gap = float(self.declare_parameter('max_marker_gap', 8.0).value)   # 組のマーカーの間の上限 [m]
        self.search_spacing = float(self.declare_parameter('search_spacing', 6.0).value)   # おおよその領域を回る間隔 [m]
        # フィールド全体を往復する間隔。カメラ（画角 70°・10 m まで）は前しか見えないので、横 5 m より離れたマーカーは
        # 横を通り過ぎても写らない（search_4 で、ゴールの 5 m 横を通って見逃した）。往復の線の間を 9 m にする
        self.coverage_spacing = float(self.declare_parameter('coverage_spacing', 9.0).value)
        # 探す地点に point_timeout 秒着けなければ（台地の上など行けない所）、飛ばして次へ
        self.point_timeout = float(self.declare_parameter('search_point_timeout', 90.0).value)
        self.search_pts = []
        self.point_since = None
        self.search_margin = float(self.declare_parameter('search_margin', 2.0).value)     # フィールドの端から離す [m]
        self.search_timeout = float(self.declare_parameter('search_timeout', 300.0).value)  # 1 つを探す時間の上限 [s]
        # ゴールは最後なので、競技の残り時間（time_limit からスタート後の時間と time_margin を引いたもの）まで探してよい
        self.time_limit = float(self.declare_parameter('time_limit', 1800.0).value)
        self.time_margin = float(self.declare_parameter('time_margin', 60.0).value)
        self.mission_start = None
        self.marker_map = mm.MarkerMap(mm.MarkerMapParams(
            min_count=int(self.declare_parameter('marker_min_count', 3).value)))

        if not path:
            raise SystemExit('mission_file を指定してください')
        self.steps = ms.load_mission(path)
        self.field = ms.load_field(path)              # 競技フィールドの角（緯度・経度）
        self.order = ms.load_order(path)              # fixed（書いた順）/ auto（最短になる順番を自動で）
        if not self.steps:
            raise SystemExit(f'{path} に route がありません')
        self.get_logger().info(f'ミッション {os.path.basename(path)}: ' +
                               ' → '.join(s.name for s in self.steps))

        self.pose = None
        self.heading_ready = False
        self.state = 'wait_pose'
        self.labels = []          # ウェイポイントごとの説明
        self.sent_count = 0
        self.last_remaining = None
        self.route_acked = False
        self.converting = None
        self.entries = []         # これから回るステップ（{'step', 'pts', 'resolved'}）
        self.segments = []        # 横切ると決めたチェックポイント（画面用）
        self.leg = None           # いまの区間：'travel'（決まった地点へ）/ 'search'（マーカーを探す）
        self.search_entry = None
        self.search_started = 0.0
        self.field_xy = []
        self.pose_hist = deque(maxlen=300)
        self.wanted = {i for s in self.steps if s.search for i in s.ids}

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.wp_pub = self.create_publisher(Path, '/planner/set_waypoints', latched)
        self.status_pub = self.create_publisher(String, '/mission/status', latched)
        self.marker_pub = self.create_publisher(MarkerArray, '/mission/markers', latched)
        self.field_pub = self.create_publisher(PolygonStamped, '/planner/keep_in', latched)
        self.create_subscription(Odometry, '/odometry/global', self.on_odom, 10)
        self.create_subscription(Imu, '/heading/imu', self.on_heading, 10)
        self.create_subscription(Path, '/planner/waypoints', self.on_remaining, 10)
        self.create_subscription(PointCloud2, '/aruco/detections', self.on_detections, 10)
        self.create_subscription(Bool, '/estop/active', self.on_estop, 10)
        self.estop_since = None          # 緊急停止が始まった時刻（止まっている間は、探す時間を数えない）
        self.from_ll = self.create_client(FromLL, 'fromLL')
        self.convert_timeout = float(self.declare_parameter('convert_timeout', 3.0).value)
        self.create_timer(0.5, self.tick)
        self.set_status('位置の推定を待っています')

    # --- 受信 ---
    def on_odom(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_of(p.orientation))
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if not self.pose_hist or t > self.pose_hist[-1][0] + 0.05:
            self.pose_hist.append((t, *self.pose))

    def on_heading(self, _msg):
        if not self.heading_ready:
            self.heading_ready = True
            self.get_logger().info('向きが決まったので、緯度・経度を map 座標に直せます')

    def on_remaining(self, msg):
        """経路計画の残りのウェイポイント（最初の 1 点はいまの位置）から進み具合を知る。"""
        if self.state != 'running':
            return
        remaining = max(len(msg.poses) - 1, 0)
        if not self.route_acked:
            # 送ったルートを経路計画が受け取るまでは、前の（向きを決める直進の）残りが届くことがある。
            # それを数えると「着いた」「ミッション完了」と誤るので、全部残っている知らせが来るまで待つ
            if remaining != self.sent_count:
                return
            self.route_acked = True
        if remaining == self.last_remaining:
            return
        self.last_remaining = remaining
        done = self.sent_count - remaining
        if 0 < done <= len(self.labels):
            self.set_status(f'{self.labels[done - 1]} に着きました（{done}/{self.sent_count}）')
        self.point_since = self.now_s()
        if remaining == 0 and done == self.sent_count:
            self.leg_finished()                      # 区間の終わり：次の区間へ（なければミッション完了）

    def on_estop(self, msg):
        now = self.now_s()
        if msg.data and self.estop_since is None:
            self.estop_since = now
            self.set_status('緊急停止中')
        elif not msg.data and self.estop_since is not None:
            paused = now - self.estop_since
            self.estop_since = None
            # 止まっていた分、探す時間・探す地点の待ち時間を延ばす（競技の残り時間は延ばさない）
            self.search_started += paused
            if self.point_since is not None:
                self.point_since += paused
            self.set_status(f'緊急停止が解除されました（{paused:.0f} 秒止まっていました）')

    # --- 状態の進め方（2 Hz）---
    def tick(self):
        if self.estop_since is not None:
            return
        if self.state == 'running' and self.leg == 'search' and self.search_entry is not None:
            e = self.search_entry
            if self.resolve(e):
                self.next_leg()                      # 見つけたら、すぐ横切りに行く（残りの探す地点は回らない）
            elif self.now_s() - self.search_started > self.search_limit(e):
                self.give_up(e, f'{self.now_s() - self.search_started:.0f} 秒探しました')
            elif self.point_since is not None and self.now_s() - self.point_since > self.point_timeout:
                self.skip_search_point()
            return
        if self.state == 'wait_pose' and self.pose is not None:
            x, y, yaw = self.pose
            if self.heading_ready:
                self.state = 'convert'
            else:
                gx, gy = x + self.init_distance * math.cos(yaw), y + self.init_distance * math.sin(yaw)
                self.send([(gx, gy)], ['向きを決めるための直進'])
                self.state = 'init_run'
                self.set_status(f'向きを決めるため {self.init_distance:.0f} m 直進します')
        if self.state == 'init_run' and self.heading_ready:
            self.state = 'convert'
        if self.state == 'convert' and self.converting is not None:
            # 返事が来ないことがある（ROS 2 のサービスの返事が落ちる）。しばらく待っても揃わなければ、やり直す
            waited = (self.get_clock().now() - self.converting['started']).nanoseconds * 1e-9
            if waited > self.convert_timeout and self.converting['index'] < len(self.converting['points']):
                self.get_logger().warn(f'fromLL の返事が {waited:.0f} 秒来ないので、'
                                       f'{self.converting["index"] + 1} 点目をもう一度頼みます')
                self.send_conversion()
        if self.state == 'convert' and self.converting is None:
            if not self.from_ll.service_is_ready():
                self.set_status('navsat_transform の fromLL サービスを待っています', throttle=10.0)
                return
            self.start_conversion()

    def start_conversion(self):
        points = []
        for s in self.steps:
            if s.search:
                points += [s.area] if s.area is not None else []
            else:
                points += [s.point] if s.kind in ('latlon', 'goal') else [s.a, s.b]
        points += self.field                              # フィールドの角も一緒に直す（最後に並べる）
        self.converting = {'points': points, 'xy': [None] * len(points), 'index': 0,
                           'started': self.get_clock().now()}
        self.get_logger().info(f'緯度・経度 {len(points)} 点を fromLL で map 座標に直します')
        self.send_conversion()

    def send_conversion(self):
        """まだ直していない次の 1 点を fromLL に頼む。

        一度にたくさん頼むと、サービスの待ち行列（10 件）からあふれた返事が来なくなる
        （チェックポイント 4 つ＋ゴール＋フィールドの角で 13 点になり、trc-dev で返事が揃わなかった）。
        """
        conv = self.converting
        i = conv['index']
        lat, lon = conv['points'][i]
        req = FromLL.Request()
        req.ll_point = GeoPoint(latitude=lat, longitude=lon, altitude=0.0)
        conv['started'] = self.get_clock().now()
        fut = self.from_ll.call_async(req)
        fut.add_done_callback(lambda f, i=i, conv=conv: self.on_converted(i, f, conv))

    def on_converted(self, i, fut, conv):
        if conv is not self.converting or conv['xy'][i] is not None or i != conv['index']:
            return                                   # やり直す前の古い返事
        try:
            p = fut.result().map_point
        except Exception as e:                       # noqa: BLE001
            self.get_logger().error(f'緯度・経度の変換に失敗しました: {e}')
            return                                   # 時間切れで、同じ点をもう一度頼む
        # 返事の取り違え（前の点の答えがもう一度届く）が trc_rovers・sand_course で起きた。
        # 直前の点との距離が、緯度・経度から求めた距離と合わなければ、はじめから直し直す
        if i > 0 and not ms.same_distance(conv['points'][i - 1], conv['points'][i], conv['xy'][i - 1], (p.x, p.y)):
            conv['restarts'] = conv.get('restarts', 0) + 1
            d_ll = ms.latlon_distance(conv['points'][i - 1], conv['points'][i])
            d_xy = math.hypot(p.x - conv['xy'][i - 1][0], p.y - conv['xy'][i - 1][1])
            self.get_logger().warn(f'fromLL の答え（{i + 1} 点目）が前の点との距離と合わないので、'
                                   f'はじめから直し直します（{conv["restarts"]} 回目。緯度・経度では {d_ll:.2f} m、'
                                   f'答えでは {d_xy:.2f} m）')
            conv['xy'] = [None] * len(conv['points'])
            conv['index'] = 0
            if conv['restarts'] % 10:
                self.send_conversion()
            else:
                # 10 回続けて合わない：すぐ頼み直しても同じ答えが返ってくるので、少し待ってから
                # （定期の見回りが、返事の来ない点として頼み直す）。合わない答えのまま走ることはしない
                self.get_logger().error('fromLL の答えが 10 回続けて合いません。少し待ってから頼み直します',
                                        throttle_duration_sec=10.0)
                conv['started'] = self.get_clock().now()
            return
        conv['xy'][i] = (p.x, p.y)
        conv['index'] += 1
        if conv['index'] < len(conv['points']):
            self.send_conversion()
        else:
            try:
                self.build_route(conv['xy'])
            except Exception:                        # noqa: BLE001  サービスの返事の中の例外は表に出ないので、ここで出す
                self.get_logger().error('ウェイポイントを作れませんでした:\n' + traceback.format_exc())
                raise

    def build_route(self, xy):
        """map 座標に直した点から、回る順番を決め、最初の区間のウェイポイントを送る。"""
        if self.field:
            corners, xy = xy[len(xy) - len(self.field):], xy[:len(xy) - len(self.field)]
            self.field_xy = corners
            poly = PolygonStamped()
            poly.header.frame_id = 'map'
            poly.header.stamp = self.get_clock().now().to_msg()
            poly.polygon.points = [Point32(x=float(x), y=float(y)) for x, y in corners]
            self.field_pub.publish(poly)
            self.get_logger().info(f'競技フィールド（角 {len(corners)} つ）の外には出ない道筋にします: '
                                   f'{[(round(x, 1), round(y, 1)) for x, y in corners]}')
        x, y, _ = self.pose
        # 緯度・経度を直した点を、ステップごとに分ける（探すステップは、おおよその領域の中心だけ・なければ空）
        per_step, k = [], 0
        for s in self.steps:
            n = self.point_count(s)
            per_step.append(list(xy[k:k + n]))
            k += n
        if self.order == 'auto':
            per_step = self.choose_order(per_step, (x, y))
        self.entries = [{'step': s, 'pts': pts, 'resolved': not s.search} for s, pts in zip(self.steps, per_step)]
        for e in self.entries:
            s = e['step']
            if s.search:
                where = (f'おおよその領域 ({e["pts"][0][0]:.1f}, {e["pts"][0][1]:.1f}) 半径 {s.radius:.0f} m の中'
                         if e['pts'] else 'フィールド全体')
                self.get_logger().info(f'{s.name}: マーカー ID {"・".join(map(str, s.ids))} の位置は分からないので、'
                                       f'{where}をカメラで探します')
        self.state = 'running'
        self.mission_start = self.now_s()
        self.next_leg()

    @staticmethod
    def point_count(s) -> int:
        """ステップごとに fromLL で直す点の数。"""
        if s.search:
            return 1 if s.area is not None else 0
        return 1 if s.kind in ('latlon', 'goal') else 2

    # --- 区間ごとに進める ---
    def next_leg(self):
        """位置の分かっているステップを続けて 1 つの区間にして送る。位置の分からないステップに来たら探す。"""
        x, y, _ = self.pose
        came_from = (x, y)
        waypoints, labels = [], []
        while self.entries:
            e = self.entries[0]
            s = e['step']
            if not e['resolved'] and not self.resolve(e):
                break
            self.entries.pop(0)
            if s.kind in ('latlon', 'goal'):
                p = e['pts'][0]
                if s.kind == 'goal':
                    goal = p
                    p = ms.approach_point(p, came_from, s.standoff)
                    self.get_logger().info(f'{s.name}: マーカー ({goal[0]:.1f}, {goal[1]:.1f}) の '
                                           f'{s.standoff:.1f} m 手前 ({p[0]:.1f}, {p[1]:.1f}) で止まります')
                waypoints.append(p)
                labels.append(s.name)
                came_from = p
            else:
                a, b = e['pts']
                side_from = came_from
                if s.side != 0:                          # 自動で決めた向きから横切る
                    gap0 = math.hypot(b[0] - a[0], b[1] - a[1])
                    nx, ny = -(b[1] - a[1]) / gap0, (b[0] - a[0]) / gap0
                    side_from = ((a[0] + b[0]) / 2 + s.side * nx * 10.0, (a[1] + b[1]) / 2 + s.side * ny * 10.0)
                pre, post, gap = ms.crossing_points(a, b, side_from, self.before, self.after)
                if gap < self.min_gap:
                    self.get_logger().warn(f'{s.name}: マーカーの間が {gap:.2f} m しかありません（通れないかも）')
                waypoints += [pre, post]
                labels += [f'{s.name} の手前', f'{s.name} の奥（通過）']
                self.segments.append((s.name, a, b))
                came_from = post
                self.get_logger().info(f'{s.name}: マーカー間 {gap:.2f} m、中点 ({(a[0]+b[0])/2:.1f}, '
                                       f'{(a[1]+b[1])/2:.1f}) を横切ります')
        if waypoints:
            self.leg = 'travel'
            self.search_entry = None
            self.last_remaining = None
            self.send(waypoints, labels)
            self.publish_markers(self.segments, waypoints)
            self.set_status(f'{labels[0]} へ向かいます（ウェイポイント {len(waypoints)} 個）')
            return
        if not self.entries:
            self.state = 'done'
            self.set_status('ミッション完了')
            return
        self.start_search(self.entries[0])

    def resolve(self, e) -> bool:
        """探しているマーカーの位置が分かったら、そのステップの点を決める。"""
        s = e['step']
        if s.kind == 'checkpoint':
            pa, pb = (self.marker_map.position(i) for i in s.ids)
            if pa is None or pb is None:
                return False
            gap = math.hypot(pb[0] - pa[0], pb[1] - pa[1])
            if not (self.min_gap * 0.5 <= gap <= self.max_marker_gap):
                return False                           # 組み合わせがおかしい（見間違い）。もう少し見る
            e['pts'] = [pa, pb]
        else:
            pg = self.marker_map.position(s.ids[0])
            if pg is None:
                return False
            e['pts'] = [pg]
        e['resolved'] = True
        self.get_logger().info(f'{s.name}: マーカー ID {"・".join(map(str, s.ids))} の位置が分かりました: '
                               + '、'.join(f'({p[0]:.1f}, {p[1]:.1f})' for p in e['pts']))
        return True

    def start_search(self, e):
        s = e['step']
        x, y, _ = self.pose
        if e['pts']:
            pts = mm.search_pattern(e['pts'][0], s.radius, (x, y), spacing=self.search_spacing, inside=self.allowed)
            where = f'おおよその領域（半径 {s.radius:.0f} m）'
        else:
            # 2 回目以降は、往復の線を半分ずらして回る（前の回で見えなかった所を通る）
            (x0, x1), (y0, y1) = self.field_bounds()
            shift = (e.get('passes', 0) % 2) * self.coverage_spacing / 2.0
            pts = mm.coverage_pattern(((x0, x1), (y0 + shift, y1)), (x, y), spacing=self.coverage_spacing,
                                      inside=self.allowed)
            where = 'フィールド全体' + (f'（{e.get("passes", 0) + 1} 回目）' if e.get('passes') else '')
        if not pts:
            self.give_up(e, '探す地点が作れません')
            return
        self.leg = 'search'
        self.search_entry = e
        self.search_started = self.now_s()
        self.last_remaining = None
        labels = [f'{s.name} を探す地点（{i + 1}/{len(pts)}）' for i in range(len(pts))]
        self.search_pts = list(pts)
        self.point_since = self.now_s()
        self.send(pts, labels)
        self.publish_markers(self.segments, pts)
        self.set_status(f'{s.name} のマーカー（ID {"・".join(map(str, s.ids))}）を{where}で探します'
                        f'（{len(pts)} 地点）')

    def skip_search_point(self):
        """いま向かっている探す地点に着けないので、飛ばして残りを送り直す。"""
        done = self.sent_count - (self.last_remaining if self.last_remaining is not None else self.sent_count)
        rest = self.search_pts[done + 1:]
        labels = self.labels[done + 1:]
        self.get_logger().warn(f'{self.labels[done] if done < len(self.labels) else "探す地点"} に '
                               f'{self.point_timeout:.0f} 秒着けないので、飛ばします')
        if not rest:
            self.leg_finished()
            return
        self.search_pts = rest
        self.last_remaining = None
        self.point_since = self.now_s()
        self.send(rest, labels)

    def search_limit(self, e) -> float:
        """このステップを探してよい秒数。最後のゴールは、競技の残り時間いっぱいまで探す。"""
        if e['step'].kind == 'goal' and len(self.entries) == 1 and self.mission_start is not None:
            left = self.time_limit - self.time_margin - (self.search_started - self.mission_start)
            return max(self.search_timeout, left)
        return self.search_timeout

    def give_up(self, e, why):
        """探しても見つからなかった。ゴールでおおよその領域があれば、その中心へ向かう（10 m 以内なら点が入る）。"""
        s = e['step']
        self.entries.remove(e)
        if s.kind == 'goal' and s.area is not None and e['pts']:
            self.get_logger().warn(f'{s.name}: {why}。見つからないので、おおよその領域の中心へ向かいます')
            e['resolved'] = True
            e['step'] = ms.Step('latlon', f'{s.name}（おおよその位置）', point=s.area)
            self.entries.insert(0, e)
        else:
            self.get_logger().warn(f'{s.name}: {why}。見つからないので、あきらめて次へ進みます')
        self.next_leg()

    def leg_finished(self):
        if self.leg == 'search' and self.search_entry is not None:
            e = self.search_entry
            if self.resolve(e):
                self.next_leg()
            elif not e['pts'] and self.now_s() - self.search_started < self.search_limit(e) - 30.0:
                e['passes'] = e.get('passes', 0) + 1     # 時間が残っていれば、もう一度回る
                elapsed = self.now_s() - self.search_started
                self.start_search(e)
                self.search_started -= elapsed            # 探した時間は通しで数える
            else:
                self.give_up(e, '探す地点をすべて回りました')
            return
        self.next_leg()

    def allowed(self, x, y) -> bool:
        """探す地点に使ってよいか（フィールドの内側 margin m）。"""
        if not self.field_xy:
            return True
        poly = self.field_xy
        m = self.search_margin
        return bool(all(ms.inside_polygon(x + dx, y + dy, poly) for dx, dy in ((m, 0), (-m, 0), (0, m), (0, -m))))

    def field_bounds(self):
        if self.field_xy:
            xs = [p[0] for p in self.field_xy]
            ys = [p[1] for p in self.field_xy]
            return (min(xs), max(xs)), (min(ys), max(ys))
        x, y, _ = self.pose
        return (x - 20.0, x + 20.0), (y - 20.0, y + 20.0)

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # --- カメラのマーカー検出 ---
    def on_detections(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        pose = self.pose_at(t)
        if pose is None:
            return
        px, py, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        pts = pc2.read_points_numpy(msg, field_names=('x', 'y', 'id'), skip_nans=True)
        for bx, by, mid in np.asarray(pts, dtype=float).reshape(-1, 3):
            mid = int(round(mid))
            before = self.marker_map.position(mid)
            self.marker_map.add(mid, (px + c * bx - s * by, py + s * bx + c * by), t, math.hypot(bx, by))
            if before is None and mid in self.wanted:
                after = self.marker_map.position(mid)
                if after is not None:
                    self.get_logger().info(f'マーカー ID {mid} を見つけました（位置 ({after[0]:.1f}, {after[1]:.1f})）')

    def pose_at(self, t):
        """その時刻のローバーの姿勢（/odometry/global の履歴からいちばん近いもの）。"""
        if not self.pose_hist:
            return None
        best = min(self.pose_hist, key=lambda h: abs(h[0] - t))
        if abs(best[0] - t) > 0.3:
            return None
        return best[1:]

    def choose_order(self, per_step, start):
        """回る順番と横切る向きを決め直す（ゴールは最後のまま）。self.steps も並べ替える。"""
        goal_i = [i for i, s in enumerate(self.steps) if s.kind == 'goal']
        movable = [i for i, s in enumerate(self.steps) if s.kind != 'goal']
        # 探すチェックポイントは、おおよその領域の中心を通る地点として順番を決める（領域がなければ最後に回す）
        last = [i for i in movable if not per_step[i]]
        movable = [i for i in movable if per_step[i]]
        items = [('point', per_step[i][0]) if self.steps[i].kind == 'latlon' or len(per_step[i]) == 1
                 else ('checkpoint', per_step[i][0], per_step[i][1]) for i in movable]
        goal = per_step[goal_i[-1]][0] if goal_i and per_step[goal_i[-1]] else None
        order, sides, total = ms.plan_order(start, items, self.before, self.after, goal)
        written = self.route_length(per_step, start)
        new_steps, new_pts = [], []
        for k, side in zip(order, sides):
            st = self.steps[movable[k]]
            st.side = side
            new_steps.append(st)
            new_pts.append(per_step[movable[k]])
        for i in last + goal_i:
            new_steps.append(self.steps[i])
            new_pts.append(per_step[i])
        self.steps = new_steps
        self.get_logger().info(f'回る順番を決めました: {" → ".join(s.name for s in self.steps)}'
                               f'（直線で約 {total:.0f} m。書いた順だと約 {written:.0f} m）')
        return new_pts

    def route_length(self, per_step, start):
        """書いた順に回ったときの直線距離（比べる用）。"""
        pos, total = start, 0.0
        for s, pts in zip(self.steps, per_step):
            if not pts:
                continue
            if s.kind == 'checkpoint' and len(pts) == 2:
                pre, post, _ = ms.crossing_points(pts[0], pts[1], pos, self.before, self.after)
                total += math.hypot(pre[0] - pos[0], pre[1] - pos[1]) + math.hypot(post[0] - pre[0], post[1] - pre[1])
                pos = post
            else:
                total += math.hypot(pts[0][0] - pos[0], pts[0][1] - pos[1])
                pos = pts[0]
        return total

    # --- 出力 ---
    def send(self, points, labels):
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = 'map'
        for px, py in points:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = float(px), float(py)
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.labels = labels
        self.sent_count = len(points)
        self.route_acked = False
        self.wp_pub.publish(path)

    def set_status(self, text, throttle=None):
        if throttle:
            self.get_logger().info(text, throttle_duration_sec=throttle)
        else:
            self.get_logger().info(text)
        self.status_pub.publish(String(data=text))

    def publish_markers(self, segments, waypoints):
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        mid = 0
        clear = Marker()
        clear.action = Marker.DELETEALL                  # 前の区間の表示を消してから描く
        arr.markers.append(clear)

        def base(kind, ns):
            nonlocal mid
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = stamp
            m.ns, m.id, m.type, m.action = ns, mid, kind, Marker.ADD
            m.pose.orientation.w = 1.0
            mid += 1
            return m

        from geometry_msgs.msg import Point
        for name, a, b in segments:
            line = base(Marker.LINE_LIST, 'checkpoint')
            line.scale.x = 0.08
            line.color.r, line.color.g, line.color.b, line.color.a = 1.0, 0.8, 0.0, 1.0
            line.points = [Point(x=a[0], y=a[1], z=0.05), Point(x=b[0], y=b[1], z=0.05)]
            arr.markers.append(line)
            for p in (a, b):
                pole = base(Marker.CYLINDER, 'marker')
                pole.pose.position.x, pole.pose.position.y, pole.pose.position.z = p[0], p[1], 0.6
                pole.scale.x = pole.scale.y = 0.2
                pole.scale.z = 1.2
                pole.color.r, pole.color.g, pole.color.b, pole.color.a = 1.0, 0.5, 0.0, 0.9
                arr.markers.append(pole)
            text = base(Marker.TEXT_VIEW_FACING, 'label')
            text.pose.position.x, text.pose.position.y, text.pose.position.z = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2, 1.5
            text.scale.z = 0.5
            text.color.r = text.color.g = text.color.b = text.color.a = 1.0
            text.text = name
            arr.markers.append(text)
        for mid in self.marker_map.seen_ids():          # カメラで見つけたマーカー（位置が分かったもの）
            p = self.marker_map.position(mid)
            if p is None:
                continue
            f = base(Marker.CYLINDER, 'found')
            f.pose.position.x, f.pose.position.y, f.pose.position.z = p[0], p[1], 0.6
            f.scale.x = f.scale.y = 0.3
            f.scale.z = 1.2
            f.color.g, f.color.b, f.color.a = 1.0, 0.4, 0.8
            arr.markers.append(f)
            t = base(Marker.TEXT_VIEW_FACING, 'found_label')
            t.pose.position.x, t.pose.position.y, t.pose.position.z = p[0], p[1], 1.6
            t.scale.z = 0.4
            t.color.r = t.color.g = t.color.b = t.color.a = 1.0
            t.text = f'ID {mid}'
            arr.markers.append(t)
        for i, (px, py) in enumerate(waypoints):
            s = base(Marker.SPHERE, 'waypoint')
            s.pose.position.x, s.pose.position.y, s.pose.position.z = px, py, 0.2
            s.scale.x = s.scale.y = s.scale.z = 0.35
            s.color.r, s.color.g, s.color.b, s.color.a = 0.2, 0.6, 1.0, 0.9
            arr.markers.append(s)
        self.marker_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    try:
        node = MissionNode()
    except SystemExit as e:
        rclpy.logging.get_logger('mission').error(str(e))
        rclpy.shutdown()
        return
    except (ValueError, OSError) as e:
        rclpy.logging.get_logger('mission').error(f'ミッションファイルを読めません: {e}')
        rclpy.shutdown()
        return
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
