# 車体状態（車体状態の集約 telemetry_node → MCU ブリッジ（LoRa）・Wi-Fi 送信）
# /telemetry/state に 1 Hz で出す。分からない値は NaN（数値）か空（文字列）

std_msgs/Header header        # stamp = まとめた時刻

# 推定位置・方位
float64 latitude              # 推定位置 [度]（/gps/filtered）
float64 longitude
float64 map_x                 # map 座標 [m]（スタート地点が原点、東 +x・北 +y）
float64 map_y
float64 heading               # 向き [rad]（ENU：東が 0、反時計回りが +）。向きが決まるまでは NaN
float64 speed                 # 速さ [m/s]

# 走行モード（DriveMode の定数）
uint8 drive_mode

# GNSS の診断情報
uint8 gnss_quality            # GGA の Fix quality と同じ番号：0 未測位／1 単独／2 DGPS・SBAS／4 RTK Fix／5 RTK Float
string gnss_fix_mode          # gnss_fix の診断の fix_mode（no_fix／gnss／rtk_float／rtk_fixed／clas_fixed）
uint8 gnss_diag_level         # 診断の重大度（diagnostic_msgs/DiagnosticStatus：0 OK／1 WARN／2 ERROR／3 STALE）

# ミッション・電源・緊急停止
string mission_status         # /mission/status
float32 battery_voltage       # [V]（/drive/battery）
bool estop_active             # 緊急停止中（/estop/active）
