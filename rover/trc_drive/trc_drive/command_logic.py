"""走行モード管理と駆動指令の選択の決まり（ROS に依存しない。test/test_command_logic.py で確かめる）。

ハード担当の設計資料（TRC2027_Doc の「テレオペと駆動指令」）に合わせた構成:

  ゲームパッド /joy ─▶ テレオペ指令生成（teleop_twist_joy）─▶ /cmd_vel_teleop ─┐
               └────▶ 走行モード管理（drive_mode_node）─▶ /drive/mode ─────────┤
  経路計画 ─▶ /cmd_vel_nav ─▶ 安全停止 ─▶ /cmd_vel_auto ────────────────────────┼▶ 駆動指令の選択 ─▶ /cmd_vel
                                                                                │   （cmd_selector_node）
"""

from dataclasses import dataclass
from typing import Optional, Sequence

STOP, AUTO, TELEOP = 0, 1, 2          # trc_msgs/DriveMode の定数と同じ
NAMES = {STOP: 'STOP', AUTO: 'AUTO', TELEOP: 'TELEOP'}


def parse_mode(text: str) -> int:
    """'auto' / 'teleop' / 'stop'（大文字・小文字どちらでも）を番号にする。"""
    key = text.strip().upper()
    for mode, name in NAMES.items():
        if name == key:
            return mode
    raise ValueError(f'走行モードは auto / teleop / stop のどれか: {text}')


@dataclass
class ModeButtons:
    """ゲームパッドのボタン番号（-1 で使わない）。機種が決まったら config/teleop.yaml で合わせる。"""
    auto: int = -1
    teleop: int = -1
    stop: int = -1


class ModeManager:
    """走行モードを決める。

    - ボタンを押した瞬間（離した状態から押した状態になったとき）にそのモードに切り替える。
      STOP のボタンは AUTO・TELEOP より優先する
    - TELEOP 中にゲームパッドの入力が joy_timeout 秒来なければ STOP にする（無線が切れたとき）。
      戻すときはもう一度ボタンを押す（勝手に走り出さないように）
    """

    def __init__(self, initial: int = STOP, buttons: Optional[ModeButtons] = None, joy_timeout: float = 0.5):
        self.mode = initial
        self.reason = '起動時の設定'
        self.buttons = buttons or ModeButtons()
        self.joy_timeout = joy_timeout
        self.last_joy: Optional[float] = None
        self.prev: Sequence[int] = ()

    def _pressed(self, buttons: Sequence[int], index: int) -> bool:
        if index < 0 or index >= len(buttons) or not buttons[index]:
            return False
        was = index < len(self.prev) and bool(self.prev[index])
        return not was

    def on_joy(self, buttons: Sequence[int], now: float) -> bool:
        """ゲームパッドの入力を受け取る。モードが変わったら True。"""
        self.last_joy = now
        b = self.buttons
        new = None
        if self._pressed(buttons, b.stop):
            new = STOP
        elif self._pressed(buttons, b.teleop):
            new = TELEOP
        elif self._pressed(buttons, b.auto):
            new = AUTO
        self.prev = list(buttons)
        if new is not None and new != self.mode:
            self.mode, self.reason = new, 'ゲームパッドのボタン'
            return True
        return False

    def set_mode(self, mode: int, reason: str) -> bool:
        """ほかから切り替える（地上局のコマンドなど）。変わったら True。"""
        if mode == self.mode:
            return False
        self.mode, self.reason = mode, reason
        return True

    def update(self, now: float) -> bool:
        """時間で決まる切り替え（ゲームパッドの途絶）。変わったら True。"""
        if self.mode == TELEOP and (self.last_joy is None or now - self.last_joy > self.joy_timeout):
            self.mode, self.reason = STOP, 'ゲームパッドの入力が途絶えた'
            return True
        return False


def select_source(mode: Optional[int], auto_age: Optional[float], teleop_age: Optional[float],
                  timeout: float) -> Optional[str]:
    """使う指令（'auto' / 'teleop'）を返す。止めるべきなら None（ゼロ速度を出す）。

    mode が分からない（走行モード管理が動いていない）ときも止める。
    選んだ指令が timeout 秒より古い（来ていない）ときも止める。
    """
    if mode == AUTO:
        return 'auto' if auto_age is not None and auto_age <= timeout else None
    if mode == TELEOP:
        return 'teleop' if teleop_age is not None and teleop_age <= timeout else None
    return None
