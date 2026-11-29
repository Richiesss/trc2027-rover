"""自律ミッション：緯度・経度で書いたチェックポイントや地点を、経路計画のウェイポイントにして順に回る。

  ros2 run trc_navigation mission_node --ros-args -p mission_file:=~/trc2027/missions/day1.yaml

ミッションファイルの書き方は trc_navigation/mission.py を参照（対応表の csv も読める）。

流れ:
  1. スタート直後は、まっすぐ init_distance [m] 進む（向きの初期化 heading_init が RTK で 3 m 走るのを待つ）
  2. 向きが決まったら、navsat_transform の fromLL サービスで、すべての緯度・経度を map 座標に直す
     （位置推定と同じ変換を使うので、GNSS と同じ座標系でずれない）
  3. チェックポイントは「手前の点」と「奥の点」に、地点はそのままウェイポイントにして、経路計画に渡す
  4. 進み具合を /mission/status に出す。最後のウェイポイントに着いたら「ミッション完了」

出力:
  /planner/set_waypoints  nav_msgs/Path              経路計画（local_planner_node）へのウェイポイント（map）
  /mission/status         std_msgs/String            いまの状態（制御履歴・画面用）
  /mission/markers        visualization_msgs/MarkerArray  チェックポイントの線分・マーカー・ウェイポイント（Foxglove 用）
"""

import math
import traceback
import os

import rclpy
from geographic_msgs.msg import GeoPoint
from geometry_msgs.msg import Point32, PolygonStamped, PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from robot_localization.srv import FromLL
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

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

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.wp_pub = self.create_publisher(Path, '/planner/set_waypoints', latched)
        self.status_pub = self.create_publisher(String, '/mission/status', latched)
        self.marker_pub = self.create_publisher(MarkerArray, '/mission/markers', latched)
        self.field_pub = self.create_publisher(PolygonStamped, '/planner/keep_in', latched)
        self.create_subscription(Odometry, '/odometry/global', self.on_odom, 10)
        self.create_subscription(Imu, '/heading/imu', self.on_heading, 10)
        self.create_subscription(Path, '/planner/waypoints', self.on_remaining, 10)
        self.from_ll = self.create_client(FromLL, 'fromLL')
        self.convert_timeout = float(self.declare_parameter('convert_timeout', 3.0).value)
        self.create_timer(0.5, self.tick)
        self.set_status('位置の推定を待っています')

    # --- 受信 ---
    def on_odom(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_of(p.orientation))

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
        if remaining == 0 and done == self.sent_count:
            self.state = 'done'
            self.set_status('ミッション完了')

    # --- 状態の進め方（2 Hz）---
    def tick(self):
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
        """map 座標に直した点から、経路計画に渡すウェイポイントを作る。"""
        if self.field:
            corners, xy = xy[len(xy) - len(self.field):], xy[:len(xy) - len(self.field)]
            poly = PolygonStamped()
            poly.header.frame_id = 'map'
            poly.header.stamp = self.get_clock().now().to_msg()
            poly.polygon.points = [Point32(x=float(x), y=float(y)) for x, y in corners]
            self.field_pub.publish(poly)
            self.get_logger().info(f'競技フィールド（角 {len(corners)} つ）の外には出ない道筋にします: '
                                   f'{[(round(x, 1), round(y, 1)) for x, y in corners]}')
        x, y, _ = self.pose
        came_from = (x, y)
        waypoints, labels, segments = [], [], []
        # 緯度・経度を直した点を、ステップごとに分ける
        per_step, k = [], 0
        for s in self.steps:
            n = 1 if s.kind in ('latlon', 'goal') else 2
            per_step.append(xy[k:k + n])
            k += n
        if self.order == 'auto':
            per_step = self.choose_order(per_step, came_from)
        xy = [p for pts in per_step for p in pts]
        k = 0
        for s in self.steps:
            if s.kind in ('latlon', 'goal'):
                p = xy[k]
                k += 1
                if s.kind == 'goal':
                    goal = p
                    p = ms.approach_point(p, came_from, s.standoff)
                    self.get_logger().info(f'{s.name}: マーカー ({goal[0]:.1f}, {goal[1]:.1f}) の '
                                           f'{s.standoff:.1f} m 手前 ({p[0]:.1f}, {p[1]:.1f}) で止まります')
                waypoints.append(p)
                labels.append(s.name)
                came_from = p
            else:
                a, b = xy[k], xy[k + 1]
                k += 2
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
                segments.append((s.name, a, b))
                came_from = post
                self.get_logger().info(f'{s.name}: マーカー間 {gap:.2f} m、中点 ({(a[0]+b[0])/2:.1f}, '
                                       f'{(a[1]+b[1])/2:.1f}) を横切ります')
        self.state = 'running'
        self.last_remaining = None
        self.send(waypoints, labels)
        self.publish_markers(segments, waypoints, xy)
        self.set_status(f'{labels[0]} へ向かいます（ウェイポイント {len(waypoints)} 個）')

    def choose_order(self, per_step, start):
        """回る順番と横切る向きを決め直す（ゴールは最後のまま）。self.steps も並べ替える。"""
        goal_i = [i for i, s in enumerate(self.steps) if s.kind == 'goal']
        movable = [i for i, s in enumerate(self.steps) if s.kind != 'goal']
        items = [('point', per_step[i][0]) if self.steps[i].kind == 'latlon'
                 else ('checkpoint', per_step[i][0], per_step[i][1]) for i in movable]
        goal = per_step[goal_i[-1]][0] if goal_i else None
        order, sides, total = ms.plan_order(start, items, self.before, self.after, goal)
        written = self.route_length(per_step, start)
        new_steps, new_pts = [], []
        for k, side in zip(order, sides):
            st = self.steps[movable[k]]
            st.side = side
            new_steps.append(st)
            new_pts.append(per_step[movable[k]])
        for i in goal_i:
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
            if s.kind == 'checkpoint':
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

    def publish_markers(self, segments, waypoints, xy):
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        mid = 0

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
