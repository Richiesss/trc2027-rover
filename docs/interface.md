# I/F 表（ハード ↔ ソフト、機能どうし）叩き台

「何を・どの形で・どれくらいの頻度でやりとりするか」をそろえるための表。
**叩き台**なので、「要確認」「未定」の欄を一緒に埋めていく。決まったら この文書とコード（`drive.yaml`・URDF・各ノード）を同時に直す。

- いまの値は、シミュレーター（`trc_sim` の `fake_sensors_node`）とソフト側のノードが前提にしている値
- トピック名・型・ノードの分け方は、ハード担当の設計資料（[TRC2027_Doc](https://github.com/tikutikuwa/TRC2027_Doc)）に合わせた（11 章）
- 印：✅ 決まっている／🔶 案（ソフト側の希望）／❓ 未定・要確認
- この表にないトピックを機能の外に出したり、外から読んだりしない。足すときは先にこの表に書く

## 1. 共通の約束

| 項目 | 約束 |
| --- | --- |
| 単位 | SI 単位（m、s、rad、rad/s、A、V）。角度は度でなく rad |
| 車体の向き | 前 +x、左 +y、上 +z（ROS の標準 REP-103） |
| 地図の向き | 東 +x、北 +y、上 +z（ENU） |
| 回る向き | 上から見て反時計回り（左回り）が + |
| 車輪の回る向き | **車体が前に進む向きを +**（左右とも）。モーターの取付で逆になる分はマイコン側で直す 🔶 |
| 時刻 | 各メッセージの `header.stamp` は、データを取った時刻（Jetson の時計）。Jetson・マイコン PC の時計は NTP などで合わせる ❓ |
| ROS のネットワーク | `ROS_DOMAIN_ID` は実機用の番号を決める ❓（開発マシンでは 28） |
| トピック名 | **頭はそのトピックを出す機能のリポジトリ名**（`trc_` を除く。例 `trc_perception` → `/perception/obstacles/static`、`trc_wheel` → `/wheel/odometry`）✅。例外は、設計資料で名前が決まっている `/cmd_vel`・`/cmd_vel_auto`・`/cmd_vel_teleop`、ドライバの既定の名前（`/gnss/*`・`/unilidar/*` など）、ROS で決まった名前（`/tf`・`/robot_description`・`/joint_states` など）。`tests/test_module_boundaries.py` が確かめる |
| 配線 | Jetson の Ethernet は通信系統用に空けておく。センサーは USB ✅ |

## 2. 機能の分け方（モジュール）

1 つの機能を直すときに、ほかの機能のファイルを触らずに済むようにする。
各機能は **3 章以降のトピックだけ**で外とつながる。中のノードの数・アルゴリズム・パラメーターは自由に変えてよい。
機能ごとのパッケージ（`rover/trc_*`）は**それぞれ別のリポジトリ**（`https://github.com/Richiesss/<パッケージ名>`）にした。`trc2027-rover` は I/F 表・scripts・機能をまたぐ試験を持つまとめ役。境目は次の決まりで守る。

| 決まり | 中身 |
| --- | --- |
| ファイルを共有しない | 機能のコード・launch は、ほかの機能のファイルを import しない。使ってよいのは独自メッセージ `trc_msgs` だけ（同じ計算が要るなら、それぞれが持つ） |
| launch は自分の機能だけ | 各機能の launch（`rover/<機能>/launch/`）は自分のノードだけを起動する。組み合わせるのは `trc_bringup` |
| 共有するトピックは表に書く | 2 つ以上の機能（シミュレーターも含む）が使うトピックは、この表に書いてから使う |
| シミュレーターも 1 つの機能 | `trc_sim` は実機と同じトピックだけでほかの機能とつながる。テストからは試験の道具として使ってよい |
| 自動で確かめる | `python3 -m pytest -q rover tests` の `tests/test_module_boundaries.py`（trc2027-rover）が上の決まりを確かめる（破ると失敗）。各機能のリポジトリの PR でも GitHub Actions で回す |

例：位置推定を直すときは `rover/trc_localization/` の中だけを触る。I/F（トピック名・型）を変えるときだけ、この表と使う側をいっしょに直す。

| 機能 | 担当 | パッケージ（リポジトリ） | 受け取る | 出す |
| --- | --- | --- | --- | --- |
| LiDAR ドライバ | ハード | unilidar_sdk2 | — | `/unilidar/cloud`、`/unilidar/imu` |
| GNSS ドライバ | ハード | gnss_fix | — | `/gnss/best`、`/diagnostics`、`/gnss/velocity`（4 章） |
| 外付けジャイロのドライバ | ハード | 未定 | — | `/gyro/imu` |
| カメラドライバ | ハード | 未定 | — | `/camera/image_raw`、`/camera/camera_info` |
| ゲームパッド | ハード | joy（`joy_node`） | — | `/joy` |
| MCU ブリッジ（マイコン通信） | ハード（Jetson 側の速度 ↔ 車輪の変換はソフトの `base_driver`） | trc_wheel（マイコンとの通信ノードは未作成） | `/wheel/command`、`/telemetry/state`（LoRa 用の項目） | `/wheel/state`、`/wheel/battery`、`/wheel/estop`、LoRa の受信データ（未定） |
| Wi-Fi 送信 | 相談 | 未作成 | `/telemetry/state` など | — |
| 位置推定 | ソフト | trc_localization | センサー、`/wheel/odometry`、`/cmd_vel`、`/perception/lidar/degenerate` | `/localization/odometry/local`、`/localization/odometry/global`、`/localization/pose`、`/localization/gps/filtered`、`/localization/heading/imu`、`/localization/gnss/quality`、TF（`map`→`odom`→`base_link`） |
| 障害物検出 | ソフト | trc_perception | `/unilidar/cloud`、`/unilidar/imu`、TF | `/perception/obstacles/*`、`/perception/terrain/*`、`/perception/lidar/degenerate` |
| マーカー検出 | ソフト | trc_perception | カメラ、TF | `/perception/aruco/detections` |
| ミッション | ソフト | trc_navigation（`mission_node`） | 位置、`/perception/aruco/detections`、`/navigation/mission/command` | `/navigation/planner/set_waypoints`、`/navigation/planner/keep_in`、`/navigation/mission/status` |
| 走行計画・追従：経路計画 | ソフト | trc_navigation（`local_planner`） | 位置、障害物、ウェイポイント | `/navigation/cmd_vel_nav`（この機能の中だけ） |
| 走行計画・追従：安全停止 | ソフト | trc_navigation（`safety_stop`） | `/navigation/cmd_vel_nav`、`/perception/obstacles/stop` | `/cmd_vel_auto`（設計資料のとおり、走行計画・追従が出す） |
| テレオペ指令生成 | ソフト | teleop_twist_joy | `/joy` | `/cmd_vel_teleop` |
| 走行モード管理 | ソフト | trc_drive（`drive_mode_node`） | `/joy`、`/drive/mode_request` | `/drive/mode` |
| 駆動指令の選択 | ソフト | trc_drive（`cmd_selector_node`） | `/drive/mode`、`/cmd_vel_auto`、`/cmd_vel_teleop` | `/cmd_vel`（**送り手はここだけ**） |
| MCU ブリッジの Jetson 側 | ソフト | trc_wheel（`base_driver_node`） | `/cmd_vel`、`/wheel/state` | `/wheel/command`、`/wheel/odometry` |
| 車体状態の集約 | ソフト | trc_telemetry（`telemetry_node`） | 位置、走行モード、GNSS の診断、ミッション、電源、緊急停止 | `/telemetry/state` |
| 記録 | ソフト | trc_logging | 位置・向き・指令・測位の状態・走行モード | CSV（制御履歴） |
| 取付位置 | 両方 | trc_description | — | TF（`base_link`→各センサー） |
| 独自メッセージ | ソフト | trc_msgs | — | `DriveMode`、`RoverState` |
| シミュレーター | ソフト | trc_sim | `/cmd_vel` または `/wheel/command` | 実機と同じセンサー・マイコンのトピック（`/unilidar/*`、`/gnss/best`、`/diagnostics`、`/gyro/imu`、`/wheel/state`、`/wheel/battery`、`/wheel/estop`、`/perception/aruco/detections`）と、表示用の `/sim/*` |
| 組み合わせ | ソフト | trc_bringup | — | 各機能の launch を組み合わせる（`sim_test`・`navigation`・`localization`・`sensors`・`record`） |

ドライバ（GNSS・LiDAR・カメラ・マイコン通信）は、それぞれ別のリポジトリでよい。
ワークスペースは vcstool の `.repos` ファイルでそろえる ✅：`vcs import rover < rover.repos`（trc2027-rover の `rover.repos`）。ドライバのリポジトリも、フォルダ構造が決まったら同じ形で足す。

## 3. 全体の流れ

```
                    ┌──────────── Jetson（ROS 2） ──────────────────────────────────────┐
LiDAR L2 ──USB──▶ unilidar_sdk2 ─ /unilidar/cloud, /unilidar/imu ─┐                       │
GNSS ─────USB──▶ gnss_fix ─────── /gnss/best, /diagnostics ───────┼▶ 位置推定・障害物検出・ │
ジャイロ ─USB──▶ ドライバ ─────── /gyro/imu ──────────────────────┤  ミッション・経路計画   │
カメラ ───USB──▶ カメラドライバ ─ /camera/* ─▶ マーカー検出 ───────┘        │ /navigation/cmd_vel_nav   │
                                                     走行計画の中の安全停止 ▼              │
ゲームパッド ─USB─▶ joy_node ─ /joy ─▶ teleop_twist_joy ─ /cmd_vel_teleop ─┐  │ /cmd_vel_auto │
                                └──▶ 走行モード管理 ─ /drive/mode ───────┼──┴▶ 駆動指令の選択│
                                                                        │       │ /cmd_vel   │
                 車体状態の集約 ─ /telemetry/state ─┐                    ▼       ▼            │
                                                    │           MCU ブリッジ（trc_wheel の base_driver）
                                                    │              │ /wheel/command ▲ /wheel/state, /wheel/battery, /wheel/estop
                                                    └────────▶ MCU ブリッジのマイコン通信（未作成）  Wi-Fi 送信（未作成）
                    └──────────────────────────────────┬─────────────────────────────┬─────┘
                                                       │ ▲ USB など ❓                  │
                 STM32F411（マイコン・LoRa 一体基板）：各輪の速度制御・通信が切れたら停止・緊急停止
                    │ ▲ UART（Packet Serial、2 台で共有）          LoRa（ES920LR3）⇅      Wi-Fi ⇅
                 RoboClaw 2x15A ×2 → モーター ×4（エンコーダ）        地上局（開始・停止・緊急停止、状態の表示）
```

## 4. センサー → ソフト

| トピック | 型 | 座標系（frame_id） | 周期 | 送り手 | 受け手 | 中身・約束 | 状態 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `/unilidar/cloud` | sensor_msgs/PointCloud2 | `unilidar_lidar` | 10 Hz | unilidar_sdk2 | 位置推定（KISS-ICP）、障害物検出 | 点群（x, y, z。強度はあれば） | ✅（ドライバの既定） |
| `/unilidar/imu` | sensor_msgs/Imu | `unilidar_imu` | 50 Hz 以上 ❓ | unilidar_sdk2 | 位置推定、障害物検出 | 回転の速さ [rad/s] と加速度 [m/s²]（重力を含む）。向き（orientation）は使わない | ✅ 周期は要確認 |
| `/gnss/best` | sensor_msgs/NavSatFix | `gnss_link` | 5 Hz（受信機の設定しだい） | gnss_fix | 位置推定 | **有効な測位すべて**（RTK Fix・Float・単独）。単独は `status = 0`、RTK（Fix・Float とも）は `2`。精度は下の約束 | ✅（ドライバの既定） |
| `/diagnostics` | diagnostic_msgs/DiagnosticArray | — | 1 Hz | gnss_fix | 位置推定（Fix と Float の区別）、車体状態の集約 | 受信機の状態。`fix_mode` = `no_fix`／`gnss`／`rtk_float`／`rtk_fixed`／`clas_fixed` | ✅（ドライバの既定） |
| `/gnss/velocity` | geometry_msgs/Vector3Stamped | `gnss_enu` | `/gnss/best` と同じ | gnss_fix | （使っていない。融合候補） | アンテナの速度（東・北・上、m/s） | ✅（ドライバの既定） |
| `/gyro/imu` | sensor_msgs/Imu | `gyro_link` | 50 Hz 以上 ❓ | ジャイロのドライバ | 位置推定（`yaw_rate_source:=gyro` のとき） | `angular_velocity.z` [rad/s]（車体の上向きの軸まわり）と相対的なヨー角（`orientation`）。加速度は測らない（`linear_acceleration_covariance[0] = -1`）。位置推定は回転の速さだけ使う | 🔶 機種は候補（TM210-G / GP） |
| `/joy` | sensor_msgs/Joy | — | 20 Hz（`autorepeat_rate`） | joy_node | テレオペ指令生成、走行モード管理 | スティック・ボタンの状態。ボタンの番号は `trc_drive/config/teleop.yaml` | 🔶 機種未定 |
| `/camera/image_raw` | sensor_msgs/Image | `camera_optical` | 15〜30 Hz（ソフトは 5 Hz に間引く） | カメラドライバ | マーカー検出 | mono8 / bgr8 / rgb8 | ❓ カメラ未定 |
| `/camera/camera_info` | sensor_msgs/CameraInfo | 同上 | 画像と同じ | カメラドライバ | マーカー検出 | 焦点距離・ゆがみ（カメラの校正で求める） | ❓ |

### GNSS の約束

gnss_fix の出力のうち、`/gnss/best` と `/diagnostics` だけを読む（測位の状態ごとに分けた `/gnss`・`/gnss/fix`・`/gnss/clas` は読まない）。
ソフト側の `gnss_adapter` が次を整えて、`/localization/gnss/checked`（位置推定用）と `/localization/gnss/quality`（GGA の Fix quality の番号）を出す。

| 項目 | 約束 | 状態 |
| --- | --- | --- |
| Fix と Float の区別 | `/gnss/best` の status はどちらも 2 なので、`/diagnostics` の `fix_mode`（`rtk_fixed`・`clas_fixed` なら Fix）で分ける。診断が 3 秒来なければ控えめに Float | ✅ |
| frame_id | ドライバの引数で `gnss_link`（URDF のアンテナの座標系）にする。違っても `gnss_adapter` が直す | ✅ |
| 精度 `position_covariance` | ドライバは NAV-COV があれば ENU に直して出し、なければ精度の概算。**0 や UNKNOWN が来たら `gnss_adapter` が測位の種類ごとの控えめな値で埋める** | ✅ |
| 上限・下限 | 受信機が楽観的すぎる値（1σ < 1 cm）は 1 cm にそろえる（`gnss_adapter`） | ✅ |
| 時刻 | `header.stamp` は受信した時刻（Jetson の時計）。GNSS の時刻は使わない | ✅（ドライバの既定） |

アンテナの位置は URDF の `gnss_link`（8 章）。

## 5. マイコン ⇄ Jetson（ROS のトピック）

ハード担当の設計資料の「MCU ブリッジ」は、`/cmd_vel` を受け取り、車輪オドメトリを出す。
ソフト側ではこれを `trc_wheel` の 2 つのノードに分ける：速度 ↔ 車輪の変換（`base_driver`、寸法は `trc_wheel/config/drive.yaml`）と、マイコンとの通信（未作成）。
2 つの間を次のトピックでつなぐ（MCU ブリッジの中のトピック。マイコンとの通信ノードをハード担当が作るときの約束）。

| トピック | 型 | 向き | 周期 | 中身・約束 | 状態 |
| --- | --- | --- | --- | --- | --- |
| `/wheel/command` | sensor_msgs/JointState | Jetson → マイコン | 20 Hz で送り続ける | `name = [left, right]`、`velocity` = **車輪の軸**（減速後）の目標の回転の速さ [rad/s]。前後の輪は同じ値 | ✅ |
| `/wheel/state` | sensor_msgs/JointState | マイコン → Jetson | 20〜50 Hz 🔶 | `name = [front_left, rear_left, front_right, rear_right]`。`position` = 車輪の軸の累積角 [rad]、`velocity` = 回転の速さ [rad/s]、`effort` = モーター電流 [A]。名前に left / right が入っていれば 2 輪でもよい | ✅ |
| `/wheel/battery` | sensor_msgs/BatteryState | マイコン → Jetson | 1 Hz | `voltage` [V]（24 V LiFePO4）。残量が出せれば `percentage`（0〜1） | ✅ |
| `/wheel/estop` | std_msgs/Bool | マイコン → Jetson | 変わったときすぐ ＋ 1 秒ごと | 緊急停止中なら true | ✅ |
| `/wheel/fault` | std_msgs/String | マイコン → Jetson | 変わったときすぐ | 異常（過電流・通信途絶・エンコーダ異常など）。なければ空 | 🔶 |

役割分担（決定済み）：
- **Jetson**：`/cmd_vel`（前進の速さ [m/s]・回る速さ [rad/s]）を左右の車輪の速さに直して送る。指令が 0.5 秒来なければ 0 を送る
- **マイコン以下**：各輪の速度のフィードバック制御（PID など）、**Jetson からの指令が途絶えたら停止**（時間は案 0.3 秒 🔶）、緊急停止（目標を 0 にする）
- 緊急停止中も Jetson は動き続ける（センサー・記録・地上局との通信は続ける。経路計画は止まって待つ）

## 6. マイコンとの通信方式（ROS の外）❓

ここが一番決まっていない。決めたいこと：

| 項目 | ソフト側の案 🔶 | 決定 |
| --- | --- | --- |
| つなぎ方 | USB シリアル（USB-UART）。Ethernet は使わない | |
| 速さ | 115200 bps | |
| Jetson → マイコン | 20 Hz：左右の目標 [rad/s]（車輪の軸）＋連番 | |
| マイコン → Jetson | 20〜50 Hz：各輪の累積角・回転の速さ・電流、電源電圧、緊急停止フラグ、マイコンの状態（エラーなど） | |
| 形式 | 最初はテキスト 1 行（例 `W,<連番>,<左>,<右>\n`、扱いやすく、ターミナルで目で読める）。足りなければチェックサム付きのバイナリに | |
| 壊れたデータ | チェックサム（または行の形）が合わないものは捨てる | |
| 指令が途絶えたとき | マイコンが 0.3 秒で停止 | |
| 緊急停止の解除 | 地上局から解除コマンド？ 手で戻す？ | |
| 減速比・エンコーダの分解能 | 累積角・速さを「車輪の軸の rad」に直すのはマイコン側 🔶（ソフト側でもよい） | |
| RoboClaw を直接つなぐ場合 | マイコンを挟まず、Jetson から RoboClaw のパケットで制御（そのときは通信が切れたときの停止を RoboClaw の機能で） | いまは RoboClaw ＋ マイコンで検討中。RoboClaw の電流計測が怪しければ、モータードライバ ＋ マイコン（速度のフィードバックをマイコンで）に変える可能性あり。どちらでも速度のフィードバックはマイコン以下で完結するので、Jetson 側（`/wheel/command`・`/wheel/state`）は変わらない |

## 7. 機能どうしのトピック（ソフトの中）

ソフトの中の機能の境目。ハード側で作る必要はないが、動作確認・記録のときに見る。

| トピック | 型 | 座標系 | 周期 | 送り手 | 受け手 | 中身 | 状態 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `/localization/odometry/local` | nav_msgs/Odometry | `odom` → `base_link` | 30 Hz | 位置推定 | 経路計画 | なめらかな位置・速さ（跳ばないが、少しずつずれる） | ✅ |
| `/localization/odometry/global` | nav_msgs/Odometry | `map` → `base_link` | 30 Hz | 位置推定 | 経路計画、ミッション、記録 | GNSS で補正した位置（`map` の原点はスタート地点、ENU） | ✅ |
| `/localization/pose` | geometry_msgs/PoseWithCovarianceStamped | `map` | 30 Hz | 位置推定 | 車体状態の集約 | `/localization/odometry/global` の位置・向きと共分散 | ✅ |
| `/localization/gps/filtered` | sensor_msgs/NavSatFix | — | 10 Hz | 位置推定 | 記録、車体状態の集約 | 推定位置の緯度経度 | ✅ |
| `/localization/gnss/quality` | std_msgs/UInt8 | — | `/gnss/best` と同じ | 位置推定（`gnss_adapter`） | 経路計画、記録、車体状態の集約 | GGA の Fix quality と同じ番号：0 未測位／1 単独／2 DGPS・SBAS／4 RTK Fix／5 RTK Float（CLAS で Fix のときも 4） | ✅ |
| `/localization/heading/imu` | sensor_msgs/Imu | `base_link` | 10 Hz | 位置推定 | ミッション、記録 | 向き（`orientation`、ENU で東が 0）。向きが決まるまでは出さない | ✅ |
| TF `map`→`odom`→`base_link` | tf2 | — | 30 Hz | 位置推定 | 全部 | 上の 2 つと同じ | ✅ |
| `/wheel/odometry` | nav_msgs/Odometry | `odom` → `base_link` | 20 Hz | MCU ブリッジ（`base_driver`） | 位置推定 | 車輪の回転から求めた速さと、それを足し合わせた位置・姿勢（設計資料のとおり）。位置推定は速さだけ使う | ✅ |
| `/localization/wheel/slip` | std_msgs/Float64 | — | — | 位置推定 | 記録 | 空転率（0 = 空転なし） | ✅ |
| `/perception/obstacles/static`・`/perception/obstacles/moving` | sensor_msgs/PointCloud2 | `base_link` | 10 Hz | 障害物検出 | 経路計画 | 止まっている物・動いている物の点 | ✅ |
| `/perception/obstacles/ground`・`/perception/terrain/points` | sensor_msgs/PointCloud2 | `base_link` | 10 Hz | 障害物検出 | 経路計画 | 地面の点・高さの地図の元 | ✅ |
| `/perception/terrain/tilt` | geometry_msgs/Vector3Stamped | `base_link` | 10 Hz | 障害物検出 | 経路計画 | 車体の傾き [rad] | ✅ |
| `/perception/obstacles/stop` | std_msgs/Bool | — | 10 Hz | 障害物検出 | 走行計画・追従（安全停止・経路計画） | 前 1.5 m に障害物があって止めるべきか | ✅ |
| `/perception/lidar/degenerate` | std_msgs/Bool | — | 10 Hz | 障害物検出 | 位置推定 | 何もない場所で LiDAR オドメトリが当てにならないか | ✅ |
| `/perception/aruco/detections` | sensor_msgs/PointCloud2 | `base_link` | 5 Hz | マーカー検出 | ミッション | 見つけたマーカー（x, y, z, id） | ✅ |
| `/navigation/planner/set_waypoints` | nav_msgs/Path | `map` | 変わったとき（latched） | ミッション | 経路計画 | 向かうウェイポイントの列 | ✅ |
| `/navigation/planner/keep_in` | geometry_msgs/PolygonStamped | `map` | 変わったとき（latched） | ミッション | 経路計画 | 出てはいけない範囲（走行可能領域） | ✅ |
| `/navigation/planner/waypoints` | nav_msgs/Path | `map` | 変わったとき | 経路計画 | ミッション | まだ着いていないウェイポイント | ✅ |
| `/navigation/cmd_vel_nav` | geometry_msgs/TwistStamped | `base_link` | 10 Hz | 経路計画 | 安全停止 | 速度指令（安全停止の前）。走行計画・追従の中だけのトピック（シミュレーターの決まった道筋の運転手も出す） | ✅ |
| `/cmd_vel_auto` | geometry_msgs/TwistStamped | `base_link` | 10 Hz | 走行計画・追従（安全停止） | 駆動指令の選択 | 安全停止を通った自律走行の速度指令 | ✅ |
| `/cmd_vel_teleop` | geometry_msgs/TwistStamped | `base_link` | `/joy` と同じ | テレオペ指令生成 | 駆動指令の選択 | ゲームパッドの速度指令（イネーブルボタンを押している間だけ） | ✅ |
| `/drive/mode` | trc_msgs/DriveMode | — | 変わったときすぐ ＋ 1 Hz（latched） | 走行モード管理 | 駆動指令の選択、車体状態の集約、記録 | `STOP`=0／`AUTO`=1／`TELEOP`=2 と切り替えた理由。TELEOP 中に `/joy` が 0.5 秒途絶えたら STOP | ✅ |
| `/drive/mode_request` | std_msgs/String | — | 必要なとき | 地上局のコマンド（予定）・試験 | 走行モード管理 | `auto`／`teleop`／`stop` | ✅ |
| `/cmd_vel` | geometry_msgs/TwistStamped | `base_link` | 10 Hz 以上 | 駆動指令の選択（**ここだけ**） | 駆動、位置推定、経路計画、記録 | モードに応じて選んだ最終の速度指令。STOP・指令が 0.5 秒来ないときはゼロ速度 | ✅ |
| `/telemetry/state` | trc_msgs/RoverState | — | 1 Hz | 車体状態の集約 | MCU ブリッジ（LoRa）、Wi-Fi 送信 | 推定位置（緯度経度・map 座標）・向き・速さ、走行モード、GNSS の診断（quality・fix_mode・重大度）、ミッションの状態、電源電圧、緊急停止 | ✅ |
| `/navigation/mission/status` | std_msgs/String | — | 変わったとき（latched） | ミッション | 記録、LoRa | ミッションの状態 | ✅ |
| `/navigation/mission/command` | std_msgs/String | — | 必要なとき | LoRa 通信 | ミッション | `start`／`pause`／`resume`／`abort`。`start` が来るまで走り出さない | 🔶 未実装 |

制御履歴（大会提出用）は `control_history_node` が 2 Hz で CSV に書く（時刻・位置・方位・指令・測位の状態・走行モード）。

## 8. 座標系と取付位置（TF）

基準 `base_link`：**左右の車輪の軸の中央**、高さは車軸の高さ。値は URDF（`rover/trc_description/urdf/rover.urdf.xacro`）に書く。
**いまの値はすべて仮**。機体ができたら実測してほしい（GNSS は cm 単位で効く）。

| 座標系 | 親 | いまの仮の値 x, y, z [m] / 向き | 測ってほしいこと | 状態 |
| --- | --- | --- | --- | --- |
| `gnss_link` | `base_link` | 0.0, 0.0, 0.50 | アンテナ（ANN-MB2）中心の位置 | ❓ |
| `unilidar_lidar` | `base_link` | 0.20, 0.0, 0.40 / 傾きなし | LiDAR の位置と傾き（前に向けて水平に付けるなら傾き 0） | ❓ |
| `unilidar_imu` | `unilidar_lidar` | 0, 0, 0 | L2 の中の IMU の位置（メーカーの値） | ❓ |
| `gyro_link` | `base_link` | 0.0, 0.0, 0.20 / 傾きなし | 外付けジャイロの向き（z 軸を車体の上向きに）。位置は効かない | ❓ |
| `camera_link`／`camera_optical` | `base_link` | （URDF に未追加） | カメラの位置・向き（下向きの角度） | ❓ |

車体の寸法（`rover/trc_wheel/config/drive.yaml`）：

| 項目 | いまの値 | 状態 |
| --- | --- | --- |
| 車輪の半径 | 0.14 m（直径 250〜300 mm を想定） | ❓ |
| モーター | 本番：goBILDA Saturn 5303 ×4（2 台は購入済み）。試作：Pololu 37D 50:1 ×2（2 輪） | ✅ |
| 左右の車輪の間隔（トレッド） | 0.6 m | ❓ |
| 前後の車輪の間隔（ホイールベース） | なし（使っていないが、回りにくさに効く） | ❓ |
| 車輪の最高速度 | 0.7 m/s（最高回転数 × 2π × 半径 / 60） | ❓ 減速比しだい |
| 回りにくさ `turn_ratio` | 1.4 | 実機でその場 1 回転の試験をして求める |
| 地上高・車体の大きさ・重さ | — | ❓（障害物を乗り越えられる高さの判定に使う） |

ソフト側の希望（寸法を決めるときの参考）🔶：
- 地上高：15 cm 以上（いまは 15 cm 未満の岩は乗り越える設定）
- トレッド：その場で回りやすいよう、ホイールベース以上
- 最高速度：0.7 m/s 程度出れば十分（経路計画の上限）

## 9. LoRa・地上局 ❓

ノードは未作成。ソフト側の案 🔶：

| 向き | 中身 | 頻度 |
| --- | --- | --- |
| 地上局 → ローバー | 開始、一時停止、再開、中止、緊急停止、緊急停止の解除 | 必要なとき（届いたことを返す） |
| ローバー → 地上局 | 時刻、緯度経度、向き、測位の状態、ミッションの進み具合（何番目の CP か）、電源電圧、緊急停止中か、異常 | 1 秒ごと、数十バイト以内 |

モジュールは ES920LR3 ✅。伝送レートは LoRa 変調 146 bps〜31 kbps、GFSK 変調 50〜150 kbps（仕様の値）。
通信距離・安定性・送信時間の制約があるので、実際に送れる量はハード担当が評価して決める ❓。大きいデータは Wi-Fi（補助の通信路）で送る ✅。

ROS 側では、車体状態の集約（`telemetry_node`）が `/telemetry/state`（`trc_msgs/RoverState`、1 Hz）にまとめる。
MCU ブリッジがその中から LoRa 用の項目を STM32 に渡し、STM32 が LoRa で送る（ハード担当の設計資料の構成）。
地上局からのコマンドは、MCU ブリッジが受け取って `/navigation/mission/command`（開始など）・`/drive/mode_request`（止める）に出す案 🔶。

決めたいこと：
- ~~緊急停止は LoRa → マイコンに直接届けるか、Jetson を通すか~~ → 緊急停止の処理はマイコン以下で完結し、Jetson の状態に依存しない（ハード担当の方針）✅。止め方は電源を切るのでなく目標の回転数を 0 にする
- Wi-Fi との使い分け（大きいデータ・確認用の画面は Wi-Fi）
- ルール改定でコントロールセンターの計算機を使ってよくなったので、地上局で何を計算するか（例：ゴールの画像からの場所の推定）

## 10. ハード担当に決めて・測ってほしいこと（まとめ）

1. ~~GNSS の出力を 4 章の形にできるか~~ → gnss_fix の `/gnss/best`・`/diagnostics` をそのまま使うことにした（`gnss_adapter` は残す）
2. マイコンとの通信方式と形式（6 章）。RoboClaw を直接つなぐか、マイコンを挟むか
3. マイコンの、指令が途絶えたときの停止時間（案 0.3 秒）、緊急停止の解除の仕方
4. モーターの減速比・エンコーダの分解能、車輪の回る向き（前進を + にそろえる）
5. 車輪の半径、トレッド、ホイールベース、地上高、重さ
6. センサーの取付位置（GNSS アンテナ・LiDAR・カメラ）
7. カメラの機種（解像度・画角）と、本番のマーカーの大きさ
8. GNSS の出力周期
9. 実機 PC の時計合わせの方法、実機の `ROS_DOMAIN_ID`
10. ~~LoRa の緊急停止の経路~~ → マイコン以下で完結（決定）
13. LoRa で実際に送れる量（ES920LR3 の評価結果）
11. ~~ワークスペースのそろえ方~~ → 機能ごとに別リポジトリ、vcstool の `rover.repos` でそろえる（決定）。ドライバを含めたフォルダ構造はハード担当の案を待って合わせる
12. 11.2 の表の「残っていること」

## 11. ハード担当の設計資料との突き合わせ

ハード担当の設計資料（[TRC2027_Doc](https://github.com/tikutikuwa/TRC2027_Doc)、8e9193c 時点）と、この表を比べた結果。

### 11.1 そろっているところ

- `/gnss/best`（NavSatFix、有効な測位すべて）：名前・中身とも同じ
- `/unilidar/cloud`・`/unilidar/imu`（ドライバの既定）、センサーは USB でつなぐ
- 駆動指令の選択は Jetson、マイコンが RoboClaw を動かす

### 11.2 食い違いと対応

設計資料の方針に合わせてソフト側を直した（PR「ハード担当の設計資料に合わせる」）。

| # | 項目 | 設計資料の案 | 対応 | 残っていること |
| --- | --- | --- | --- | --- |
| 1 | 速度指令 → 車輪の速さの変換 | MCU ブリッジが `/cmd_vel` を受け取る | MCU ブリッジを 2 つに分けた：Jetson 側の `base_driver`（`/cmd_vel` → `/wheel/command`、寸法は `drive.yaml`）と、マイコンとの通信（未作成）。外から見ると設計資料のとおり | マイコンとの通信方式（6 章） |
| 2 | 車輪オドメトリ | `/wheel/odometry`（nav_msgs/Odometry、位置・姿勢・速度） | MCU ブリッジ（`trc_wheel` の `base_driver`）が出す。位置・姿勢も埋めた。マイコンからは `/wheel/state` | — |
| 3 | `/cmd_vel` の型 | `geometry_msgs/TwistStamped` | `/cmd_vel`・`/navigation/cmd_vel_nav`・`/cmd_vel_auto`・`/cmd_vel_teleop` をすべて TwistStamped にした | — |
| 4 | テレオペと走行モード | `/joy` → `/cmd_vel_teleop`、`/drive/mode`、`/cmd_vel_auto` → 駆動指令の選択 → `/cmd_vel` | そのとおり作った（teleop_twist_joy、`drive_mode_node`、`cmd_selector_node`、`trc_msgs/DriveMode`）。`/control_mode` はやめて `/drive/mode` に一本化 | ゲームパッドの機種・ボタンの番号、実機での途絶の判定 |
| 5 | GNSS | `/gnss/best`、`/diagnostics`、`/gnss/velocity` | `/gnss/best` と `/diagnostics`（`fix_mode`）だけを読むようにした。`/localization/gnss/quality` はソフト側（`gnss_adapter`）で作る | `/gnss/velocity` を使うか |
| 6 | 外付けジャイロ | `/gyro/imu`（ヨー角と `angular_velocity.z`） | 位置推定に `yaw_rate_source:=gyro` を足した（回転の速さだけ使う。坂での傾きは L2 の加速度計で割り戻す）。シミュレーターも `/gyro/imu` を出す。**既定はまだ L2 内蔵 IMU** | 機種の決定、取付の向き、周期。実機のデータで比べてから既定を切り替える |
| 7 | 地上局に送る状態 | `/telemetry/state`（`trc_msgs/RoverState`）、`/localization/pose` | そのとおり作った（`telemetry_node`、`localization_pose_node`） | 回線ごとに送る項目・周期（LoRa は数十バイト以内） |
| 8 | カメラ画像 | `/camera/image_raw` | マーカー検出が `/camera/image_raw` を読むようにした | カメラの機種 |
| 9 | 車輪の速さの単位・周期・途絶時の扱い | 未定 | 5 章の案のまま | 決めてほしい |
| 10 | バッテリー・緊急停止・異常 | 項目なし | 5 章の案のまま。`/telemetry/state` にも入れた | マイコンから出してほしい |

### 11.3 機能の分け方を設計資料に合わせた（2026-12-10）

設計資料（ros2-topics.md）の「どの機能がどのトピックを出すか」に、リポジトリ（機能）の分け方を合わせた。

| トピック | 設計資料の送り手 | 前の送り手 | いま |
| --- | --- | --- | --- |
| `/cmd_vel_auto` | 走行計画・追従 | 周辺認識（trc_perception の安全停止） | trc_navigation（安全停止を移した。`/navigation/cmd_vel_nav` は走行計画の中だけ） |
| `/telemetry/state` | 車体状態の集約 | trc_logging | trc_telemetry（新しく分けた） |
| `/wheel/odometry`（位置・姿勢・速度） | MCU ブリッジ | trc_drive（`base_driver`、速さだけ） | trc_wheel（新しく分けた。位置・姿勢も埋めた） |

あわせて、**トピック名の頭をリポジトリ名にそろえた**（1 章の「トピック名」）。設計資料で名前が決まっているトピックは変えていない。

| 前 | いま |
| --- | --- |
| `/obstacles/*`・`/terrain/*`・`/aruco/detections`・`/lidar/degenerate` | `/perception/…` |
| `/planner/*`・`/mission/*`・`/safety/active`・`/cmd_vel_nav`・`/goal_pose` | `/navigation/…` |
| `/odometry/*`・`/gps/filtered`・`/heading/imu`・`/gnss/quality`・`/gnss/checked`・`/wheel/slip`・`/imu/level`・`/lidar/twist`・`/lidar/odom`・`/kiss/*`・`/set_pose` | `/localization/…` |
| `/drive/battery`・`/estop/active`・`/drive/fault`（マイコンから） | `/wheel/battery`・`/wheel/estop`・`/wheel/fault` |
| `/fake/*`・`/localization/path`・`/gnss/path`（シミュレーターの表示用） | `/sim/…` |
| リポジトリ `trc_mcu_bridge` | `trc_wheel`（`/wheel/odometry` を出すので） |
`/gyro/imu` は資料では「ヨー角と `angular_velocity.z`」を使うとあるが、いまは回る速さだけを使う（向きの基準は GNSS で決めるため）。

### 11.4 設計資料で分かったこと（この表に反映する予定）

- マイコンは STM32F411CEU6。RoboClaw 2x15A 2 台を 1 本の UART（Packet Serial、Multi-Unit Mode、アドレス 0x80・0x81）でつなぐ。→ 6 章の「マイコンを挟む」で進める。Jetson ⇄ STM32 の通信方式は未定のまま
- **LoRa は STM32 と同じ基板**。→ 地上局からの緊急停止はマイコンが直接止められる（9 章の決めたいことの答え）
- モーターは ServoCity 5303（188:1）×4。→ 運転電圧での無負荷回転数を教えてほしい（8 章の最高速度を計算し直す）
- 車輪とモーターの対応（図の番号と車体上の位置）は未定。→ `/wheel/state` の `name` を決めるときに合わせる
- USB は 6 口要るが Jetson は 5 口。→ ハブか接続方式の見直し（ハード側）
- バッテリーは設計資料では未定（ソフト側は 24 V LiFePO4 と聞いている）。→ 確認したい
