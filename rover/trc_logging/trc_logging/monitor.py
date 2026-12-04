"""遠隔モニタ（monitor_web_node）の中身のうち、ROS に依存しない部分。test/test_monitor.py で確認できる。

  - LogBuffer      : /rosout の最近の行をためておく（番号つき。ブラウザは「前回の続き」だけ取りに来る）
  - resolve_file   : URL のパスを、記録フォルダの中のファイルに直す（フォルダの外は読ませない）
  - list_dir       : 記録フォルダの一覧（新しい順）
  - client_allowed : 接続元の IP が許可した範囲（localhost・Tailscale など）か
"""

import collections
import ipaddress
import os
import threading
import time
from typing import Dict, Iterable, List, Optional

# rcl_interfaces/msg/Log の level
LEVEL_NAMES = {10: 'DEBUG', 20: 'INFO', 30: 'WARN', 40: 'ERROR', 50: 'FATAL'}

# 既定で接続を許す範囲：自分自身・Tailscale（100.64.0.0/10）
DEFAULT_ALLOW = ['127.0.0.0/8', '::1/128', '100.64.0.0/10', 'fd7a:115c:a1e0::/48']

# ブラウザの中で表示する（ダウンロードでなく）ファイルの種類
TEXT_SUFFIXES = ('.log', '.md', '.csv', '.txt', '.yaml', '.yml', '.json')


class LogBuffer:
    """最近のログを最大 maxlen 行ためる。各行に通し番号 seq をつける。"""

    def __init__(self, maxlen: int = 1000):
        self._lines = collections.deque(maxlen=maxlen)
        self._seq = 0
        self._lock = threading.Lock()

    def add(self, stamp: float, level: int, name: str, msg: str) -> None:
        with self._lock:
            self._seq += 1
            self._lines.append({
                'seq': self._seq,
                'stamp': stamp,
                'level': LEVEL_NAMES.get(level, str(level)),
                'name': name,
                'msg': msg,
            })

    def since(self, seq: int, min_level: int = 0, limit: int = 500) -> Dict:
        """seq より後の行（min_level 以上）。最後の番号も返す（次はそこから取りに来る）。"""
        level_of = {v: k for k, v in LEVEL_NAMES.items()}
        with self._lock:
            rows = [r for r in self._lines
                    if r['seq'] > seq and level_of.get(r['level'], 0) >= min_level]
            last = self._seq
        return {'last': last, 'lines': rows[-limit:]}


def resolve_file(roots: Dict[str, str], url_path: str) -> Optional[str]:
    """'logs/scenarios_x/results.md' のようなパスを実際のパスに直す。

    先頭は roots の名前（logs・bags など）。roots の外を指す（.. やシンボリックリンクで外へ出る）ときは None。
    """
    parts = [p for p in url_path.strip('/').split('/') if p]
    if not parts or parts[0] not in roots:
        return None
    root = os.path.realpath(roots[parts[0]])
    path = os.path.realpath(os.path.join(root, *parts[1:]))
    if path != root and not path.startswith(root + os.sep):
        return None
    if not os.path.exists(path):
        return None
    return path


def list_dir(path: str) -> List[Dict]:
    """フォルダの中身を新しい順に。隠しファイルは出さない。"""
    out = []
    try:
        names = os.listdir(path)
    except OSError:
        return out
    for name in names:
        if name.startswith('.'):
            continue
        full = os.path.join(path, name)
        try:
            st = os.stat(full)
        except OSError:
            continue
        is_dir = os.path.isdir(full)
        out.append({
            'name': name,
            'dir': is_dir,
            'size': 0 if is_dir else st.st_size,
            'mtime': st.st_mtime,
        })
    out.sort(key=lambda e: e['mtime'], reverse=True)
    return out


def read_tail(path: str, max_bytes: int) -> str:
    """テキストファイルの最後の max_bytes だけ読む（長いログでも重くならないように）。"""
    size = os.path.getsize(path)
    with open(path, 'rb') as f:
        if size > max_bytes:
            f.seek(size - max_bytes)
            data = f.read()
            nl = data.find(b'\n')       # 途中で切れた最初の行は捨てる
            data = data[nl + 1:] if nl >= 0 else data
            head = f'（最後の {max_bytes // 1024} KB だけ表示。全体は「ダウンロード」から）\n'
            return head + data.decode('utf-8', errors='replace')
        return f.read().decode('utf-8', errors='replace')


def parse_networks(cidrs: Iterable[str]):
    return [ipaddress.ip_network(c.strip(), strict=False) for c in cidrs if c.strip()]


def client_allowed(addr: str, networks) -> bool:
    """接続元の IP が networks のどれかに入っていれば True。networks が空なら誰でも許す。"""
    if not networks:
        return True
    try:
        ip = ipaddress.ip_address(addr.split('%')[0])
    except ValueError:
        return False
    if ip.version == 6 and ip.ipv4_mapped:      # ::ffff:100.x.x.x の形で来ることがある
        ip = ip.ipv4_mapped
    return any(ip.version == n.version and ip in n for n in networks)


def age(stamp: Optional[float], now: Optional[float] = None) -> Optional[float]:
    """最後に受け取ってからの秒数（受け取っていなければ None）。"""
    if stamp is None:
        return None
    return round((now if now is not None else time.time()) - stamp, 1)
