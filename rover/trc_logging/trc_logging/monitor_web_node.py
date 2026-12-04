"""遠隔モニタ：ローバーの状態・実行中のログ・記録ファイルを、ブラウザで見られるようにする Web サーバー。

  ros2 run trc_logging monitor_web_node
  → Mac のブラウザで http://trc-dev:8780 （Tailscale 越しなら学外からでも）

ページは 3 つ：
  状態          位置・GNSS・向き・速さ・指令・ミッション・電圧・緊急停止など（1 秒ごとに更新、古い値は色が変わる）
  ログ          /rosout（全ノードの出力）を流し見。重さ・ノード名でしぼれる
  記録ファイル   ~/trc2027/logs と ~/trc2027/bags の中身。テキストはその場で表示、ほかはダウンロード

見るだけ（ローバーに指令は送らない）。使う通信量は状態 1 回 1 KB 程度なので、細い回線でも動く。

パラメータ:
  port      8780
  address   0.0.0.0（受け付ける自分の IP）
  allow     接続を許す接続元（CIDR をカンマ区切り）。既定は localhost と Tailscale（100.64.0.0/10）。
            大会会場で Wi-Fi ルーターから直接見るときは、その範囲（例 192.168.0.0/16）を足す。空なら誰でも
  roots     見せるフォルダ（名前=パスのカンマ区切り）。既定 logs=~/trc2027/logs,bags=~/trc2027/bags
"""

import json
import math
import os
import shutil
import socket
import threading
import time
import urllib.parse
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Log
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import BatteryState, Imu, NavSatFix
from std_msgs.msg import Bool, Float32, Float64, String, UInt8

from trc_logging import monitor
from trc_logging.history import enu_yaw_to_compass_deg
from trc_logging.monitor_page import PAGE

GNSS_LABELS = {4: 'RTK Fix', 5: 'RTK Float', 2: 'DGNSS', 1: '単独', 0: '測位なし'}
TEXT_VIEW_BYTES = 256 * 1024


def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _num(x, digits):
    if x is None or (isinstance(x, float) and math.isnan(x)):
        return None
    return round(float(x), digits)


class MonitorWebNode(Node):

    def __init__(self):
        super().__init__('monitor_web')
        port = int(self.declare_parameter('port', 8780).value)
        address = self.declare_parameter('address', '0.0.0.0').value
        allow = self.declare_parameter('allow', ','.join(monitor.DEFAULT_ALLOW)).value
        roots = self.declare_parameter(
            'roots', 'logs=~/trc2027/logs,bags=~/trc2027/bags').value

        self.networks = monitor.parse_networks(allow.split(','))
        self.roots = {}
        for item in roots.split(','):
            if '=' in item:
                name, path = item.split('=', 1)
                self.roots[name.strip()] = os.path.expanduser(path.strip())
        self.logs = monitor.LogBuffer(1000)
        self.started = time.time()
        self.lock = threading.Lock()
        self.v = {}       # 最新の値
        self.t = {}       # 受け取った時刻（壁時計）

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sub = self.create_subscription
        sub(NavSatFix, '/gps/filtered', lambda m: self.put('fix', (m.latitude, m.longitude)), 10)
        sub(Odometry, '/odometry/global', self.on_odom, 10)
        sub(Imu, '/heading/imu', lambda m: self.put(
            'heading', enu_yaw_to_compass_deg(_yaw(m.orientation))), 10)
        sub(UInt8, '/gnss/quality', lambda m: self.put('gnss', m.data), 10)
        sub(Twist, '/cmd_vel', lambda m: self.put('cmd', (m.linear.x, m.angular.z)), 10)
        sub(String, '/mission/status', lambda m: self.put('mission', m.data), latched)
        sub(BatteryState, '/drive/battery', lambda m: self.put('battery', m.voltage), 5)
        sub(Bool, '/estop/active', lambda m: self.put('estop', m.data), 5)
        sub(Bool, '/obstacles/stop', lambda m: self.put('obstacle_stop', m.data), 5)
        sub(Float32, '/obstacles/front_distance', lambda m: self.put('front', m.data), 5)
        sub(Float64, '/wheel/slip', lambda m: self.put('slip', m.data), 5)
        sub(Bool, '/lidar/degenerate', lambda m: self.put('degenerate', m.data), 5)
        sub(Log, '/rosout', self.on_log, 100)

        handler = self.make_handler()
        self.server = ThreadingHTTPServer((address, port), handler)
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.get_logger().info(
            f'遠隔モニタ: http://{socket.gethostname()}:{port}  （許可: {allow or "誰でも"}）')

    # --- 受け取り ---
    def put(self, key, value):
        with self.lock:
            self.v[key] = value
            self.t[key] = time.time()

    def on_odom(self, m):
        v = m.twist.twist.linear
        self.put('odom', (m.pose.pose.position.x, m.pose.pose.position.y, math.hypot(v.x, v.y)))

    def on_log(self, m):
        if m.name == self.get_name():
            return
        stamp = m.stamp.sec + m.stamp.nanosec * 1e-9
        self.logs.add(stamp, m.level, m.name, m.msg)

    # --- 返す中身 ---
    def status(self):
        now = time.time()
        with self.lock:
            v = dict(self.v)
            t = dict(self.t)

        def item(key, value):
            return {'value': value, 'age': monitor.age(t.get(key), now)}

        fix = v.get('fix')
        odom = v.get('odom')
        cmd = v.get('cmd')
        gnss = v.get('gnss')
        disk = None
        logs_root = self.roots.get('logs')
        if logs_root and os.path.isdir(logs_root):
            free = shutil.disk_usage(logs_root).free
            disk = round(free / 1e9, 1)
        return {
            'host': socket.gethostname(),
            'domain_id': os.environ.get('ROS_DOMAIN_ID', '0'),
            'time': datetime.now().astimezone().isoformat(timespec='seconds'),
            'uptime': round(now - self.started),
            'disk_free_gb': disk,
            'items': {
                'mission': item('mission', v.get('mission')),
                'latlon': item('fix', [_num(fix[0], 7), _num(fix[1], 7)] if fix else None),
                'gnss': item('gnss', None if gnss is None else f'{GNSS_LABELS.get(gnss, gnss)}（{gnss}）'),
                'map_xy': item('odom', [_num(odom[0], 2), _num(odom[1], 2)] if odom else None),
                'heading': item('heading', _num(v.get('heading'), 1)),
                'speed': item('odom', _num(odom[2], 2) if odom else None),
                'cmd': item('cmd', [_num(cmd[0], 2), _num(cmd[1], 2)] if cmd else None),
                'battery': item('battery', _num(v.get('battery'), 2)),
                'estop': item('estop', v.get('estop')),
                'obstacle_stop': item('obstacle_stop', v.get('obstacle_stop')),
                'front': item('front', _num(v.get('front'), 2)),
                'slip': item('slip', _num(v.get('slip'), 2)),
                'degenerate': item('degenerate', v.get('degenerate')),
            },
        }

    def make_handler(self):
        node = self

        class Handler(BaseHTTPRequestHandler):
            server_version = 'trc-monitor'

            def log_message(self, fmt, *args):   # アクセスのたびに画面へ出さない
                pass

            def send_body(self, code, body: bytes, ctype, extra=None):
                self.send_response(code)
                self.send_header('Content-Type', ctype)
                self.send_header('Content-Length', str(len(body)))
                self.send_header('Cache-Control', 'no-store')
                for k, val in (extra or {}).items():
                    self.send_header(k, val)
                self.end_headers()
                self.wfile.write(body)

            def send_json(self, obj):
                self.send_body(200, json.dumps(obj, ensure_ascii=False).encode(),
                               'application/json; charset=utf-8')

            def do_GET(self):
                if not monitor.client_allowed(self.client_address[0], node.networks):
                    self.send_body(403, '許可していない接続元です\n'.encode(), 'text/plain; charset=utf-8')
                    return
                url = urllib.parse.urlparse(self.path)
                q = urllib.parse.parse_qs(url.query)
                try:
                    if url.path == '/':
                        self.send_body(200, PAGE.encode(), 'text/html; charset=utf-8')
                    elif url.path == '/api/status':
                        self.send_json(node.status())
                    elif url.path == '/api/rosout':
                        since = int(q.get('since', ['0'])[0])
                        level = int(q.get('level', ['0'])[0])
                        self.send_json(node.logs.since(since, level))
                    elif url.path == '/api/files':
                        self.files(q.get('path', [''])[0])
                    elif url.path.startswith('/files/'):
                        self.file(urllib.parse.unquote(url.path[len('/files/'):]), 'download' in q)
                    else:
                        self.send_body(404, b'not found\n', 'text/plain')
                except (BrokenPipeError, ConnectionResetError):
                    pass
                except ValueError:
                    self.send_body(400, b'bad request\n', 'text/plain')

            def files(self, path):
                if not path.strip('/'):
                    entries = [{'name': n, 'dir': True, 'size': 0,
                                'mtime': os.path.getmtime(p) if os.path.exists(p) else 0}
                               for n, p in node.roots.items()]
                    self.send_json({'path': '', 'entries': entries})
                    return
                full = monitor.resolve_file(node.roots, path)
                if full is None or not os.path.isdir(full):
                    self.send_body(404, b'not found\n', 'text/plain')
                    return
                self.send_json({'path': path.strip('/'), 'entries': monitor.list_dir(full)})

            def file(self, path, download):
                full = monitor.resolve_file(node.roots, path)
                if full is None or not os.path.isfile(full):
                    self.send_body(404, b'not found\n', 'text/plain')
                    return
                name = os.path.basename(full)
                if not download and name.lower().endswith(monitor.TEXT_SUFFIXES):
                    text = monitor.read_tail(full, TEXT_VIEW_BYTES)
                    self.send_body(200, text.encode(), 'text/plain; charset=utf-8')
                    return
                size = os.path.getsize(full)
                self.send_response(200)
                self.send_header('Content-Type', 'application/octet-stream')
                self.send_header('Content-Length', str(size))
                self.send_header('Content-Disposition',
                                 "attachment; filename*=UTF-8''" + urllib.parse.quote(name))
                self.end_headers()
                with open(full, 'rb') as f:
                    shutil.copyfileobj(f, self.wfile, 1 << 16)

        return Handler

    def destroy_node(self):
        self.server.shutdown()
        self.server.server_close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MonitorWebNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
