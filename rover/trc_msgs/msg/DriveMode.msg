# 走行モード（走行モード管理 drive_mode_node → 駆動指令の選択 cmd_selector_node・車体状態の集約）
# /drive/mode に出す。変わったときすぐ ＋ 1 秒ごと（TRANSIENT_LOCAL：あとから起動したノードも最新を受け取れる）

uint8 STOP = 0     # 止まる（駆動指令の選択がゼロ速度を出す）
uint8 AUTO = 1     # 自律走行（/cmd_vel_auto を使う）
uint8 TELEOP = 2   # 手動操作（ゲームパッド。/cmd_vel_teleop を使う）

std_msgs/Header header
uint8 mode
string reason      # 切り替えた理由（例「ゲームパッドの入力が途絶えた」）。なければ空
