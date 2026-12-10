#!/usr/bin/env python3
"""シミュレーターで色々な状況（シナリオ）を順に走らせ、結果を表にまとめる。

  ./scripts/run_scenarios.sh                    # 全部（35〜45 分）
  ./scripts/run_scenarios.sh --only gap,narrow  # 一部だけ
  ./scripts/run_scenarios.sh --list             # シナリオの一覧

シナリオごとに sim_test.launch.py を起動して（foxglove なし）、次を測る:
  到着     : すべてのウェイポイントに着いたか、かかった秒数
  最接近   : 本当の通り道と障害物のいちばん近い距離（ローバーの半径 0.45 m より大きければぶつかっていない）
  位置誤差 : 推定位置と本当の位置の差（平均・最大）
  向き誤差 : 推定の向き（/localization/odometry/global）と本当の向きの差の最大
  安全停止 : 安全停止がかかった回数
  他ローバー: ほかのチームのローバー（動く障害物）との中心どうしの最短距離。1.0 m 未満なら接触で不合格
  転倒・転落: 砂地のシナリオで、車体が転倒したり、くぼみに落ちたりしたら不合格
結果は ~/trc2027/logs/scenarios_<日時>.md と .csv に保存する。
"""

import argparse
import bisect
import csv
import datetime
import math
import os
import signal
import subprocess
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

ROBOT_RADIUS = 0.45
# これより低い物（小石・低い岩）は乗り越えるとみなす。障害物検出の height_threshold（0.15 m）に、
# 点群の誤差（2 cm）と余裕を足した値。ちょうど 15 cm の岩は検出できたりできなかったりで、
# 上に乗っても「接触」と数えていた（search_1 の 15.2 cm の岩。車輪 250〜300 mm なら乗り越えられる高さ）
PASSABLE_HEIGHT = 0.18
ROVER_CONTACT = 1.0                 # ほかのローバーと中心どうしがこれより近ければ接触（どちらも半径約 0.5 m）


@dataclass
class Scenario:
    name: str
    desc: str
    args: dict = field(default_factory=dict)
    waypoints: str = '18,0'
    timeout: float = 150.0
    max_pos_err: float = 0.5        # これを超えたら不合格 [m]
    expect_reach: bool = True
    course: str = ''                # コース名（fake_world.COURSES）：緯度・経度のチェックポイントを回る（mission_node）
    search: bool = False            # 本番と同じく、CP1 以外のマーカーとゴールはカメラで探す（make_sim_mission --search）
    max_safety_stops: int = None    # 安全停止がこの回数を超えたら不合格（舞う砂でむやみに止まらないか）
    freeze: bool = False            # Jetson が固まる試験：指令が止まったあと、マイコン側で止まり続けるか（着かなくてよい）


SCENARIOS = [
    Scenario('baseline', '基準：RTK Fix のまま 18 m 先へ（途中に長い壁）'),
    Scenario('heading_200', 'スタートの向きが南西（東から 200°）', {'heading_deg': '200.0'}),
    Scenario('gnss_outage_30', 'GNSS が 15 秒後から 30 秒途切れる', {'gnss_events': '15:30:outage'},
             max_pos_err=1.0),
    Scenario('gnss_float', 'GNSS が 10 秒後から 40 秒 RTK Float（誤差 30 cm）', {'gnss_events': '10:40:float'},
             max_pos_err=1.0),
    Scenario('gnss_single', 'GNSS が 10 秒後から 30 秒 単独測位（誤差 2.5 m）', {'gnss_events': '10:30:single'},
             max_pos_err=3.0),
    Scenario('gnss_nocov', 'GNSS が 10 秒後から 30 秒 精度不明の単独測位（GGA だけ・共分散 0）',
             {'gnss_events': '10:30:nocov'}, max_pos_err=3.0),
    Scenario('gnss_jump', 'GNSS が 25 秒後に 1 回だけ 5 m 跳ぶ（RTK Fix のふり）', {'gnss_jump': '25:5'},
             max_pos_err=1.0),
    Scenario('lidar_drop', 'LiDAR が 20 秒後から 3 秒止まる', {'lidar_drop': '20:3'}),
    Scenario('imu_bias', 'IMU の回転の速さが 0.01 rad/s ずれている', {'imu_bias': '0.01'}),
    Scenario('gap', '幅 2.0 m のすき間を抜けて 14 m 先へ', {'layout': 'gap'}, waypoints='14,0'),
    Scenario('narrow', 'すき間が 1.0 m（通れない）。壁の端を回って 14 m 先へ', {'layout': 'narrow'},
             waypoints='14,0', timeout=200.0),
    Scenario('dead_end', 'まっすぐ行くと袋小路（U 字）。回り込んで 14 m 先へ', {'layout': 'dead_end'},
             waypoints='14,0', timeout=200.0),
    Scenario('clutter', '岩が 11 個ばらまかれた中を抜けて 14 m 先へ', {'layout': 'clutter'}, waypoints='14,0'),
    Scenario('square', '4 地点を回る（約 60 m）', waypoints='18,-10;18,0;0,-10;0,0', timeout=320.0),
    Scenario('estop', '走っている途中（20 秒後）に地上局から 15 秒間の緊急停止。止まり、解除後に最後まで行く',
             {'estop': '20:15'}, timeout=200.0),
    Scenario('driver_freeze', 'Jetson が固まる（25 秒後に駆動ノードが指令を送らなくなる）。マイコン側で止まり続ける',
             {'driver_freeze': '25.0'}, timeout=60.0, expect_reach=False, freeze=True),
    Scenario('checkpoints', '緯度・経度のチェックポイント 2 つを跨ぎ切って最後の地点へ', {'layout': 'checkpoints'},
             course='checkpoints', timeout=240.0),
    Scenario('checkpoints_h200', '同じコースを、スタートの向き 東から 200° で', {'layout': 'checkpoints',
             'heading_deg': '200.0'}, course='checkpoints', timeout=240.0),
    # --- 砂地（fake_terrain.py）---
    Scenario('sand_dunes', '砂地：登れる砂丘を 2 つ越えて 18 m 先へ（空転 15 %、通り道に物はない）',
             {'layout': 'open', 'terrain': 'dunes', 'slip': '0.15'}, timeout=200.0),
    Scenario('sand_steep', '砂地：登れない急な砂丘（40°）が通り道をふさぐ。回り込んで 16 m 先へ',
             {'layout': 'open', 'terrain': 'steep', 'slip': '0.15'}, waypoints='16,0', timeout=240.0),
    Scenario('sand_pit', '砂地：通り道に深さ 1 m のくぼみ（崖のふち）。落ちずに 16 m 先へ',
             {'layout': 'open', 'terrain': 'pit', 'slip': '0.15'}, waypoints='16,0', timeout=200.0),
    Scenario('sand_trap', '砂地：見た目では分からないやわらかい砂（半径 1.5 m）にはまる。抜け出して 14 m 先へ',
             {'layout': 'open', 'soft_sand': '7,0,1.5', 'slip': '0.15'}, waypoints='14,0', timeout=240.0),
    Scenario('sand_dust', '砂地：舞い上がる砂（1 スキャンに平均 3 塊）の中を 18 m 先へ',
             {'layout': 'open', 'dust': '3.0', 'slip': '0.1'}, max_safety_stops=3),
    Scenario('sand_bare', '砂地：周りに何もない模様のない砂地で、GNSS が 15 秒後から 30 秒途切れる',
             {'world': 'bare', 'ground_mode': 'resample', 'slip': '0.1', 'gnss_events': '15:30:outage'},
             max_pos_err=1.0),
    # --- 鳥取ローバーチャレンジを想定したコース（fake_world.TRC_*）---
    Scenario('trc_entry', '本番想定：約 45×50 m のフィールドでチェックポイント 4 つ → ゴール（砂地・空転 15 %）',
             {'layout': 'trc', 'terrain': 'trc', 'slip': '0.15'}, course='trc', timeout=1800.0, max_pos_err=1.0),
    Scenario('trc_full', '本番想定：同じコースで、CP3 のあと斜面ゾーンの台地（高さ 2.5 m）に登って俯瞰撮影地点に寄る',
             {'layout': 'trc', 'terrain': 'trc', 'slip': '0.15'}, course='trc_full', timeout=1800.0,
             max_pos_err=1.0),
    Scenario('trc_auto', '本番想定：台地の上の俯瞰撮影地点へ、経由地点なしで（高さの地図からスロープを見つける）',
             {'layout': 'trc', 'terrain': 'trc', 'slip': '0.15'}, course='trc_auto', timeout=1800.0,
             max_pos_err=1.0),
    Scenario('trc_shuffled', '本番想定：順番をばらばらに書いたミッションを、回る順番と向きを自動で決めて回る（＋台地の上）',
             {'layout': 'trc', 'terrain': 'trc', 'slip': '0.15'}, course='trc_shuffled', timeout=1800.0,
             max_pos_err=1.0),
    Scenario('trc_search', '本番想定：座標は CP1 だけ。CP2〜CP4 はおおよその領域、ゴールは ID だけを手がかりにカメラで探す',
             {'layout': 'trc', 'terrain': 'trc', 'slip': '0.15'}, course='trc', search=True, timeout=1800.0,
             max_pos_err=1.0),
    # --- ほかのチームのローバー（動く障害物。fake_rovers.py）---
    Scenario('rover_cross', 'ほかのローバーが通り道を横切る（9 m 先を左右に 0.4 m/s で往復）',
             {'layout': 'open', 'rovers': '9,-6,9,6,0.4,5'}, timeout=200.0),
    Scenario('rover_headon', 'ほかのローバーが正面から来る（同じ線の上を 0.3 m/s で往復）',
             {'layout': 'open', 'rovers': '15,0,2,0,0.3,0'}, timeout=200.0),
    Scenario('rover_parked', 'ほかのローバーが通り道の 9 m 先に止まっている',
             {'layout': 'open', 'rovers': '9,0,9,0,0,0'}, timeout=200.0),
    Scenario('rover_follow', '前を同じ向きにゆっくり（0.2 m/s）走るローバーがいる',
             {'layout': 'open', 'rovers': '4,0,30,0,0.2,0'}, timeout=240.0),
    Scenario('rover_two', '2 台が別々に横切る（7 m 先と 12 m 先）',
             {'layout': 'open', 'rovers': '7,-5,7,5,0.35,3; 12,6,12,-6,0.45,8'}, timeout=240.0),
    Scenario('rover_fast', 'こちらより速い（0.6 m/s）ローバーが 2 台、斜めに横切る',
             {'layout': 'open', 'rovers': '5,-6,9,6,0.6,2; 14,7,10,-7,0.6,6'}, timeout=240.0),
    Scenario('trc_rovers', '本番想定：trc_auto のコースを、ほかのチームのローバー 3 台が走る中で',
             {'layout': 'trc', 'terrain': 'trc', 'slip': '0.15',
              'rovers': '8,-10,16,2,0.3,0; 34,-6,34,14,0.3,20; 25,18,8,10,0.25,40'},
             course='trc_auto', timeout=1800.0, max_pos_err=1.0),
    Scenario('sand_course', '砂地：砂丘・空転・舞う砂の中で、チェックポイント 2 つを回る',
             {'layout': 'checkpoints', 'terrain': 'dunes', 'slip': '0.15', 'dust': '1.0'},
             course='checkpoints', timeout=300.0),
]
HALF_LENGTH = 0.6                   # 機体の長さ 1.2 m（規定の上限）の半分
HALF_WIDTH = 0.4                    # 機体の幅 0.8 m の半分（この距離より近い低い物は、車体の下を通った）

NODE_PATTERN = ('ekf_node|navsat_transform_node|kiss_icp_node|robot_state_publisher|foxglove_bridge|'
                'trc_(localization|logging|telemetry|perception|navigation|drive|wheel|sim)/lib|ros2 launch trc_bringup')


def stop_leftovers():
    """自分のユーザーで動いている前回のノードだけを止める（他の人が同じ機体で動かしているものは触らない）。"""
    me = str(os.getuid())
    subprocess.run(['pkill', '-u', me, '-INT', '-f', NODE_PATTERN], check=False)
    time.sleep(2.0)
    subprocess.run(['pkill', '-u', me, '-KILL', '-f', NODE_PATTERN], check=False)
    time.sleep(0.5)
    # 止めたノードの共有メモリ（/dev/shm/fastrtps_*）が残ると、次のノードが通信できずに止まることがある。
    # fastdds shm clean は、どのプロセスも使っていないものだけを消す（この試験自身のものは残る）
    try:
        subprocess.run(['fastdds', 'shm', 'clean'], check=False, capture_output=True, timeout=20)
    except (FileNotFoundError, subprocess.TimeoutExpired):
        pass


def warn_other_users():
    """他のユーザーが同じ機体で ROS のノードを動かしていれば知らせる（ROS_DOMAIN_ID が同じだと混ざる）。"""
    out = subprocess.run(['pgrep', '-a', '-f', NODE_PATTERN], capture_output=True, text=True).stdout
    me = os.getuid()
    others = []
    for line in out.splitlines():
        pid = int(line.split()[0])
        try:
            if os.stat(f'/proc/{pid}').st_uid != me:
                others.append(line[:120])
        except FileNotFoundError:
            pass
    if others:
        print(f'[注意] 他のユーザーが ROS のノードを動かしています（{len(others)} 個）。'
              f'ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID", "0")} が同じだとトピックが混ざります:',
              file=sys.stderr)
        for o in others[:5]:
            print(f'    {o}', file=sys.stderr)


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def stamp_of(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


class Monitor:
    """シナリオの間、トピックを見て数字を集める。"""

    def __init__(self, node):
        from nav_msgs.msg import Odometry, Path as PathMsg
        from rcl_interfaces.msg import Log
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from sensor_msgs.msg import PointCloud2
        from std_msgs.msg import Bool, Float64, String
        from sensor_msgs.msg import JointState
        self.node = node
        self.pos_err = []
        self.yaw_err = []
        self.yaw_log = []               # (時刻, x, y, 本当の向き, 向きの誤差) 向き誤差の時系列（あとで調べる用）
        self.truth = []                 # (x, y)
        self.truth_t = []               # (時刻, x, y)
        self.estop_log = []             # (時刻, 緊急停止中か)
        self.last_wheel_cmd = None      # 最後に車輪の指令が来た時刻
        self.truth_seen = 0
        self.truth_pending = []         # まだ推定の向きが届いていない本当の姿勢 (時刻, 向き)
        self.world = None
        self.est = []                   # (t, yaw)
        self.safety_on = False
        self.safety_count = 0
        self.done_time = None
        self.skipped = 0
        self.stuck = 0
        self.mission_done = None
        self.objects = None
        self.dead = None
        self.subs = [
            node.create_subscription(Float64, '/sim/position_error', lambda m: self.pos_err.append(m.data), 50),
            node.create_subscription(PathMsg, '/sim/truth_path', self.on_truth, 5),
            node.create_subscription(Odometry, '/localization/odometry/global', self.on_est, 50),
            node.create_subscription(Bool, '/navigation/safety/active', self.on_safety, 20),
            node.create_subscription(Log, '/rosout', self.on_log, 100),
            node.create_subscription(PointCloud2, '/sim/world', self.on_world,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
            node.create_subscription(PointCloud2, '/sim/obstacles', self.on_objects,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
            node.create_subscription(String, '/sim/event', self.on_event, 10),
            node.create_subscription(Float64, '/sim/rover_distance', self.on_rover, 20),
            node.create_subscription(Bool, '/wheel/estop', self.on_estop, 10),
            node.create_subscription(JointState, '/wheel/command', self.on_wheel_cmd, 10),
        ]
        self.rover_min = float('inf')
        self.rover_contacts = 0
        self.rover_touching = False
        self.start = time.monotonic()
        self.start_wall = time.time()
        self.start_ros = self.now()
        self.end_reason = None
        self.end_elapsed = 0.0

    def destroy(self):
        for s in self.subs:
            self.node.destroy_subscription(s)

    def on_world(self, msg):
        from sensor_msgs_py import point_cloud2 as pc2
        pts = pc2.read_points_numpy(msg, field_names=('x', 'y', 'z'))
        self.world = pts[pts[:, 2] > 0.15][:, :2].astype(float)

    def on_objects(self, msg):
        from sensor_msgs_py import point_cloud2 as pc2
        pts = pc2.read_points_numpy(msg, field_names=('x', 'y', 'z'))   # z は地面からの高さ
        self.objects = np.asarray(pts, dtype=float).reshape(-1, 3)

    def on_rover(self, msg):
        self.rover_min = min(self.rover_min, msg.data)
        touching = msg.data < ROVER_CONTACT
        if touching and not self.rover_touching:
            self.rover_contacts += 1
        self.rover_touching = touching

    def on_event(self, msg):
        if self.dead is None:
            self.dead = msg.data

    def on_est(self, msg):
        t = stamp_of(msg.header)
        if not self.est or t > self.est[-1][0]:
            self.est.append((t, yaw_of(msg.pose.pose.orientation)))
            if len(self.est) > 3000:
                del self.est[:1000]
            if self.truth_pending:
                self.compare_yaw()

    def est_yaw_at(self, t):
        ts = [e[0] for e in self.est]
        i = bisect.bisect_left(ts, t)
        if i == 0 or i >= len(ts):
            return None
        (t0, a0), (t1, a1) = self.est[i - 1], self.est[i]
        w = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        return a0 + w * math.atan2(math.sin(a1 - a0), math.cos(a1 - a0))

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def on_estop(self, msg):
        if not self.estop_log or self.estop_log[-1][1] != msg.data:
            self.estop_log.append((self.now(), bool(msg.data)))

    def on_wheel_cmd(self, msg):
        self.last_wheel_cmd = self.now()

    def moved(self, t0, t1):
        """t0〜t1 のあいだに本当の位置が動いた距離のいちばん大きい値（そのあいだの点がなければ None）。"""
        pts = np.array([(x, y) for t, x, y in self.truth_t if t0 <= t <= t1])
        if len(pts) < 2:
            return None
        return float(np.max(np.hypot(*(pts - pts[0]).T)))

    def on_truth(self, msg):
        poses = msg.poses
        self.truth = [(p.pose.position.x, p.pose.position.y) for p in poses]
        self.truth_t = [(stamp_of(p.header), p.pose.position.x, p.pose.position.y) for p in poses]
        new = poses[self.truth_seen:] if len(poses) > self.truth_seen else poses[-1:]
        self.truth_seen = len(poses)
        self.truth_pending += [(stamp_of(p.header), yaw_of(p.pose.orientation),
                                p.pose.position.x, p.pose.position.y) for p in new]
        self.compare_yaw()

    def compare_yaw(self):
        """推定の向きが届いた分から、本当の向きと比べる（推定は処理の分だけ遅れて届く）。"""
        if not self.est:
            return
        latest = self.est[-1][0]
        rest = []
        for item in self.truth_pending:
            t, truth, x, y = item
            if t > latest:
                rest.append(item)                       # まだ推定が追いついていない
                continue
            est = self.est_yaw_at(t)
            if est is not None:
                d = est - truth
                err = math.degrees(math.atan2(math.sin(d), math.cos(d)))
                self.yaw_err.append(abs(err))
                self.yaw_log.append((t, x, y, math.degrees(truth), err))
        self.truth_pending = rest[-50:]

    def on_safety(self, msg):
        if msg.data and not self.safety_on:
            self.safety_count += 1
        self.safety_on = msg.data

    def on_log(self, msg):
        # 前のシナリオの残りのログ（遅れて届いたもの）は数えない
        if msg.stamp.sec + msg.stamp.nanosec * 1e-9 < self.start_wall - 1.0:
            return
        if msg.name == 'mission' and 'ミッション完了' in msg.msg and self.mission_done is None:
            self.mission_done = time.monotonic() - self.start
        if msg.name != 'local_planner':
            return
        if 'すべてのウェイポイントに着きました' in msg.msg and self.done_time is None:
            self.done_time = time.monotonic() - self.start
        elif '次へ進みます' in msg.msg:
            self.skipped += 1
        elif 'その場で回って' in msg.msg:
            self.stuck += 1

    def clearance(self, low: bool = False):
        """通り道と物体のいちばん近い距離。low=True なら、乗り越えられる低い物（PASSABLE_HEIGHT 未満）だけ。"""
        # 物体だけの点（/sim/obstacles。z は地面からの高さ）があればそれを使う（砂丘の地面を障害物と数えないように）
        w = self.objects if self.objects is not None else self.world
        if w is not None and self.objects is not None and len(w):
            # 低い物は、障害物検出も地面として扱う（乗り越える）。ぶつかったかは、高い所の点だけで見る
            w = w[w[:, 2] < PASSABLE_HEIGHT] if low else w[w[:, 2] >= PASSABLE_HEIGHT]
        elif low:
            return float('inf')
        if w is None or not self.truth:
            return float('nan')
        if len(w) == 0:
            return float('inf')
        t = np.array(self.truth)
        best = float('inf')
        for k in range(0, len(t), 200):                 # メモリを使いすぎないよう分けて計算
            seg = t[k:k + 200]
            d = np.hypot(seg[:, None, 0] - w[None, :, 0], seg[:, None, 1] - w[None, :, 1])
            best = min(best, float(d.min()))
        return best


def run_one(node, sc: Scenario, log_dir: Path, timeout_scale: float, extra_args=()):
    import rclpy
    stop_leftovers()
    args = ['ros2', 'launch', 'trc_bringup', 'sim_test.launch.py', 'foxglove:=false',
            f'waypoints:={sc.waypoints}'] + [f'{k}:={v}' for k, v in sc.args.items()] + list(extra_args)
    if sc.course:
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        from make_sim_mission import write_sim_mission
        mission = write_sim_mission(str(log_dir / f'mission_{sc.name}'), float(sc.args.get('heading_deg', 90.0)),
                                    course=sc.course, search=sc.search)
        args.append(f'mission:={mission}')
    log_path = log_dir / f'scenario_{sc.name}.log'
    with open(log_path, 'w') as log:
        proc = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        mon = Monitor(node)
        limit = sc.timeout * timeout_scale
        try:
            def finished():
                return mon.mission_done is not None if sc.course else mon.done_time is not None
            while True:
                if finished():
                    mon.end_reason = 'finished'
                elif mon.dead is not None:
                    mon.end_reason = f'{mon.dead}の知らせ'
                elif time.monotonic() - mon.start >= limit:
                    mon.end_reason = f'時間切れ（{limit:.0f} 秒）'
                elif proc.poll() is not None:
                    mon.end_reason = f'launch が終わった（終了コード {proc.returncode}）'
                if mon.end_reason:
                    break
                rclpy.spin_once(node, timeout_sec=0.1)
            mon.end_elapsed = time.monotonic() - mon.start
            # 終わったあと少しだけ待って、最後の道筋も受け取る
            end = time.monotonic() + 1.5
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
        finally:
            try:
                os.killpg(proc.pid, signal.SIGINT)
                proc.wait(timeout=10)
            except (ProcessLookupError, subprocess.TimeoutExpired):
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            mon.destroy()

    with open(log_dir / f'truth_{sc.name}.csv', 'w') as f:          # 本当の通り道（map 座標）
        f.write('x,y\n' + ''.join(f'{x:.3f},{y:.3f}\n' for x, y in mon.truth))
    with open(log_dir / f'yaw_{sc.name}.csv', 'w') as f:            # 向きの誤差の時系列（ROS 時刻・本当の位置）
        f.write('t,x,y,truth_deg,err_deg\n' + ''.join(
            f'{t:.2f},{x:.2f},{y:.2f},{a:.1f},{e:.1f}\n' for t, x, y, a, e in mon.yaw_log))
    clear = mon.clearance()
    low = mon.clearance(low=True)
    notes = f'高さ {PASSABLE_HEIGHT * 100:.0f} cm 未満の低い物の上を通った（最接近 {low:.2f} m）' \
        if math.isfinite(low) and low < HALF_WIDTH else ''
    pe = np.array(mon.pos_err) if mon.pos_err else np.array([float('nan')])
    ye = max(mon.yaw_err) if mon.yaw_err else float('nan')
    done_time = mon.mission_done if sc.course else mon.done_time
    reached = done_time is not None and mon.skipped == 0
    problems = []
    if sc.expect_reach and not reached:
        problems.append('着かない' if done_time is None else f'ウェイポイントを {mon.skipped} 個飛ばした')
    crossed = ''
    score = ''
    if sc.course:
        from trc_sim import fake_world as fw
        from trc_navigation import mission as ms
        from trc_sim import fake_course
        spec = fake_course.get_course(sc.course)
        results = []
        for step in spec['route']:
            if 'checkpoint' in step:
                a, b = (spec['markers'][i] for i in step['checkpoint'])
                results.append((step['name'], ms.crossed_fully(mon.truth, a, b, HALF_LENGTH)))
        crossed = ' '.join(f'{n}{"○" if ok else "×"}' for n, ok in results)
        missed = [n for n, ok in results if not ok]
        if missed:
            problems.append(f'{"・".join(missed)} を跨ぎ切っていない')
        t = np.array(mon.truth) if mon.truth else np.empty((0, 2))
        if spec.get('field') and len(t):
            (x0, x1), (y0, y1) = spec['field']
            if np.any((t[:, 0] < x0) | (t[:, 0] > x1) | (t[:, 1] < y0) | (t[:, 1] > y1)):
                problems.append('フィールドの外に出た')
        if spec.get('goal') and len(t):
            # 本番の採点：ゴールのマーカーから機体のいちばん近い所まで。車体の半分（0.5 m）を引いて近似する
            gx, gy = spec['goal']
            d_goal = max(0.0, math.hypot(t[-1, 0] - gx, t[-1, 1] - gy) - 0.5)
            p_goal = max(0.0, 1.0 - (0.0 if d_goal < 0.2 else d_goal) / 10.0)
            used = done_time if done_time else 1800.0
            p_time = max(0.0, 1.0 - used / 1800.0) if not missed and done_time else 0.0
            score = (f'CP {len(results) - len(missed)}/{len(results)}・ゴールまで {d_goal:.2f} m（ゴール点 {p_goal:.2f}）'
                     f'・{used / 60:.1f} 分（時間点 {p_time:.2f}）')
    if mon.dead:
        problems.append(f'{mon.dead}した')
    if 'estop' in sc.args:
        # 緊急停止の間（止まりきるまでの 1.5 秒を除く）に動いていないか
        spans, on_t = [], None
        for t_, on in mon.estop_log:
            if on:
                on_t = t_
            elif on_t is not None:
                spans.append((on_t, t_))
                on_t = None
        if not spans:
            problems.append('緊急停止が起きなかった（または解除されなかった）')
        for a, b in spans:
            d = mon.moved(a + 1.5, b)
            notes = (notes + '・' if notes else '') + f'緊急停止 {b - a:.0f} 秒・その間に動いた距離 {d if d is not None else float("nan"):.2f} m'
            if d is None or d > 0.15:
                problems.append('緊急停止中に動いた' if d is not None else '緊急停止中の位置が分からない')
    if sc.freeze:
        if mon.last_wheel_cmd is None:
            problems.append('車輪の指令が一度も来なかった')
        else:
            before = mon.moved(mon.start_ros, mon.last_wheel_cmd)
            after = mon.moved(mon.last_wheel_cmd + 1.0, mon.now())
            notes = (notes + '・' if notes else '') + f'指令が止まるまでに {before or 0:.1f} m 進み、止まってから {after if after is not None else float("nan"):.2f} m 動いた'
            if not before or before < 1.0:
                problems.append('指令が止まる前に走っていない')
            if after is None or after > 0.15:
                problems.append('指令が止まったのに動き続けた')
    if sc.freeze and mon.end_reason.startswith('時間切れ'):
        pass                                     # 着かないのが正しい
    elif mon.end_reason != 'finished' and not mon.end_reason.startswith('時間切れ'):
        problems.append(f'試験が {mon.end_elapsed:.0f} 秒で止まった（{mon.end_reason}）')
    elif mon.end_reason.startswith('時間切れ'):
        problems.append(mon.end_reason)
    if sc.max_safety_stops is not None and mon.safety_count > sc.max_safety_stops:
        problems.append(f'安全停止 {mon.safety_count} 回 > {sc.max_safety_stops} 回')
    if not math.isnan(clear) and clear < ROBOT_RADIUS:
        problems.append(f'接触（{clear:.2f} m）')
    if mon.rover_contacts:
        problems.append(f'ほかのローバーに接触 {mon.rover_contacts} 回（最短 {mon.rover_min:.2f} m）')
    if np.nanmax(pe) > sc.max_pos_err:
        problems.append(f'位置誤差 {np.nanmax(pe):.2f} m > {sc.max_pos_err} m')
    return {
        'name': sc.name, 'desc': sc.desc,
        'result': '合格' if not problems else '不合格',
        'problems': '・'.join(problems),
        'time_s': round(done_time, 1) if done_time else '',
        'checkpoints': crossed,
        'score': score,
        'clearance_m': round(clear, 2),
        'notes': notes,
        'pos_err_mean_m': round(float(np.nanmean(pe)), 3),
        'pos_err_max_m': round(float(np.nanmax(pe)), 3),
        'yaw_err_max_deg': round(ye, 1),
        'safety_stops': mon.safety_count,
        'rover_min_m': round(mon.rover_min, 2) if math.isfinite(mon.rover_min) else '',
        'stuck': mon.stuck,
        'log': str(log_path),
    }


def parse_seeds(text: str):
    """'10' → 1〜10、'3-7' → 3〜7、'1,4,9' → 1・4・9。"""
    text = text.strip()
    if text.isdigit():
        return list(range(1, int(text) + 1))
    out = []
    for part in text.split(','):
        part = part.strip()
        if '-' in part:
            a, b = part.split('-', 1)
            out += list(range(int(a), int(b) + 1))
        elif part:
            out.append(int(part))
    return out


def random_scenario(seed: int, search: bool = False) -> Scenario:
    """乱数のコース seed を回すシナリオ。地形・物体・スタートの向き・ほかのローバーはコースが決める。"""
    from trc_sim import fake_course
    c = fake_course.random_course(seed)
    name = f'search_{seed}' if search else f'random_{seed}'
    desc = ('（カメラで探す）' if search else '') + ' / '.join(c['info'])
    return Scenario(name, desc,
                    {'layout': 'random', 'course_seed': str(seed), 'slip': '0.15',
                     'heading_deg': f'{c["heading_deg"]:.1f}'},
                    course=f'random:{seed}', search=search, timeout=1800.0, max_pos_err=1.0)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--only', default='', help='カンマ区切りのシナリオ名')
    ap.add_argument('--list', action='store_true', help='シナリオの一覧を出して終わる')
    ap.add_argument('--timeout-scale', type=float, default=1.0, help='時間切れまでの秒数の倍率（遅い機体用）')
    ap.add_argument('--log-dir', default=os.path.expanduser('~/trc2027/logs'))
    ap.add_argument('--random', default='',
                    help='乱数のコース（fake_course.py）を回す。"10"（1〜10 番）、"3-7"、"1,4,9" のように番号を書く。'
                         '--only と一緒に使うと両方回す')
    ap.add_argument('--launch-arg', action='append', default=[], metavar='名前:=値',
                    help='全シナリオの sim_test.launch.py に足す引数（何度でも書ける）。例 --launch-arg yaw_rate_source:=gyro')
    ap.add_argument('--search', action='store_true',
                    help='--random のコースを、本番と同じく CP1 以外のマーカーとゴールをカメラで探して回る')
    a = ap.parse_args()

    if a.list:
        for sc in SCENARIOS:
            print(f'{sc.name:16s} {sc.desc}')
        return 0
    chosen = [] if a.random else SCENARIOS
    if a.only:
        names = [n.strip() for n in a.only.split(',') if n.strip()]
        unknown = set(names) - {s.name for s in SCENARIOS}
        if unknown:
            print(f'知らないシナリオ: {", ".join(sorted(unknown))}（--list で一覧）', file=sys.stderr)
            return 2
        chosen = [s for s in SCENARIOS if s.name in names]
    if a.random:
        chosen = chosen + [random_scenario(n, a.search) for n in parse_seeds(a.random)]

    warn_other_users()
    import rclpy
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    log_dir = Path(a.log_dir) / f'scenarios_{stamp}'
    log_dir.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('scenario_runner')
    rows = []
    try:
        for i, sc in enumerate(chosen, 1):
            print(f'[{i}/{len(chosen)}] {sc.name}: {sc.desc} ...', flush=True)
            r = run_one(node, sc, log_dir, a.timeout_scale, a.launch_arg)
            rows.append(r)
            print(f'    → {r["result"]}  到着 {r["time_s"] or "-"} s  最接近 {r["clearance_m"]} m  '
                  f'位置誤差 平均 {r["pos_err_mean_m"]} / 最大 {r["pos_err_max_m"]} m  '
                  f'向き誤差 最大 {r["yaw_err_max_deg"]}°  安全停止 {r["safety_stops"]} 回'
                  + (f'  他ローバー 最短 {r["rover_min_m"]} m' if r['rover_min_m'] != '' else '')
                  + (f'  通過 {r["checkpoints"]}' if r['checkpoints'] else '')
                  + (f'\n      採点の目安：{r["score"]}' if r['score'] else '')
                  + (f'  （{r["problems"]}）' if r['problems'] else '')
                  + (f'  ［参考：{r["notes"]}］' if r['notes'] else ''), flush=True)
    except KeyboardInterrupt:
        print('中断しました', file=sys.stderr)
    finally:
        stop_leftovers()
        node.destroy_node()
        rclpy.shutdown()

    if not rows:
        return 1
    csv_path = log_dir / 'results.csv'
    with open(csv_path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    md = ['| シナリオ | 内容 | 結果 | 到着 [s] | 最接近 [m] | 位置誤差 平均/最大 [m] | 向き誤差 最大 [°] | 安全停止 | 通過 | 問題 |',
          '| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |']
    for r in rows:
        md.append(f'| {r["name"]} | {r["desc"]} | {r["result"]} | {r["time_s"] or "-"} | {r["clearance_m"]} | '
                  f'{r["pos_err_mean_m"]} / {r["pos_err_max_m"]} | {r["yaw_err_max_deg"]} | {r["safety_stops"]} | '
                  f'{r["checkpoints"] or "-"} | {r["problems"]} |')
    md_path = log_dir / 'results.md'
    md_path.write_text('\n'.join(md) + '\n')
    passed = sum(r['result'] == '合格' for r in rows)
    print(f'\n合格 {passed} / {len(rows)}　結果: {md_path}')
    print('\n'.join(md))
    return 0 if passed == len(rows) else 1


if __name__ == '__main__':
    sys.exit(main())
