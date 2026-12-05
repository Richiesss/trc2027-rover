# I/F 表（ハード ↔ ソフト、機能どうし）叩き台

「何を・どの形で・どれくらいの頻度でやりとりするか」をそろえるための表。
**叩き台**なので、「要確認」「未定」の欄を一緒に埋めていく。決まったら この文書とコード（`drive.yaml`・URDF・各ノード）を同時に直す。

- いまの値は、シミュレーター（`fake_sensors_node`）とソフト側のノードが前提にしている値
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
| トピック名 | 機能の外に出すトピックは `/` から始まる名前（名前空間なし）。機能の中だけで使うものは自由 🔶 |
| 配線 | Jetson の Ethernet は通信系統用に空けておく。センサーは USB ✅ |

## 2. 機能の分け方（モジュール）

1 つの機能を直すときに、ほかの機能のファイルを触らずに済むようにする。
各機能は **3 章以降のトピックだけ**で外とつながる。中のノードの数・アルゴリズム・パラメーターは自由に変えてよい。

| 機能 | 担当 | パッケージ（リポジトリ） | 受け取る | 出す |
| --- | --- | --- | --- | --- |
| LiDAR ドライバ | ハード | unilidar_sdk2 | — | `/unilidar/cloud`、`/unilidar/imu` |
| GNSS ドライバ | ハード | gnss_fix | — | `/gnss/best`、`/gnss/quality` 🔶（4 章） |
| カメラドライバ | ハード | 未定 | — | `/camera/image`、`/camera/camera_info` 🔶 |
| マイコン通信 | ハード | 未作成 | `/wheel/command` | `/wheel/state`、`/drive/battery`、`/estop/active` |
| LoRa 通信 | 相談 | 未作成 | `/rover/status` 🔶 | `/mission/command` 🔶 |
| 位置推定 | ソフト | trc_localization | センサー、`/wheel/odom`、`/cmd_vel`、`/lidar/degenerate` | `/odometry/local`、`/odometry/global`、`/gps/filtered`、`/heading/imu`、TF（`map`→`odom`→`base_link`） |
| 障害物検出 | ソフト | trc_perception | `/unilidar/cloud`、`/unilidar/imu`、TF | `/obstacles/*`、`/terrain/*`、`/lidar/degenerate` |
| マーカー検出 | ソフト | trc_perception | カメラ、TF | `/aruco/detections` |
| ミッション | ソフト | trc_navigation（`mission_node`） | 位置、`/aruco/detections`、`/mission/command` | `/planner/set_waypoints`、`/planner/keep_in`、`/mission/status` |
| 経路計画 | ソフト | trc_navigation（`local_planner`） | 位置、障害物、ウェイポイント | `/cmd_vel_nav` |
| 安全停止 | ソフト | trc_perception（`safety_stop`） | `/cmd_vel_nav`、`/obstacles/stop` | `/cmd_vel` |
| 駆動（Jetson 側） | ソフト | trc_drive | `/cmd_vel`、`/wheel/state` | `/wheel/command`、`/wheel/odom` |
| 記録 | ソフト | trc_logging | 位置・向き・指令・測位の状態 | CSV（制御履歴） |
| 取付位置 | 両方 | trc_description | — | TF（`base_link`→各センサー） |

ドライバ（GNSS・LiDAR・カメラ・マイコン通信）は、それぞれ別のリポジトリでよい。
ワークスペースは vcstool の `.repos` ファイルでそろえる（どのリポジトリのどの版を使うか）🔶。

## 3. 全体の流れ

```
                    ┌──────────── Jetson（ROS 2） ─────────────────────────────┐
LiDAR L2 ──USB──▶ unilidar_sdk2 ─ /unilidar/cloud, /unilidar/imu ─┐              │
GNSS ─────USB──▶ gnss_fix ─────── /gnss/best, /gnss/quality ──────┼▶ 位置推定・   │
カメラ ───USB──▶ カメラドライバ ─ /camera/* ─▶ マーカー検出 ───────┤  障害物検出・ │
                                                                   │  ミッション・ │
                                                                   │  経路計画     │
                 base_driver ◀── /cmd_vel ◀── 安全停止 ◀── /cmd_vel_nav           │
                    │ ▲                                                            │
     /wheel/command │ │ /wheel/state, /drive/battery, /estop/active               │
                 マイコン通信ノード（未作成）     LoRa 通信ノード（未作成）         │
                    └──────────────────────────────────┬────────────────────────┘
                    │ ▲  UART / USB など ❓              │ ▲
                 マイコン（各輪の速度制御・             LoRa（ES920LR3）
                 通信が切れたら停止・緊急停止）           ⇅
                    │ ▲                                地上局（開始・停止・緊急停止、状態の表示）
                 RoboClaw など → モーター ×4（エンコーダ）
```

## 4. センサー → ソフト

| トピック | 型 | 座標系（frame_id） | 周期 | 送り手 | 受け手 | 中身・約束 | 状態 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `/unilidar/cloud` | sensor_msgs/PointCloud2 | `unilidar_lidar` | 10 Hz | unilidar_sdk2 | 位置推定（KISS-ICP）、障害物検出 | 点群（x, y, z。強度はあれば） | ✅（ドライバの既定） |
| `/unilidar/imu` | sensor_msgs/Imu | `unilidar_imu` | 50 Hz 以上 ❓ | unilidar_sdk2 | 位置推定、障害物検出 | 回転の速さ [rad/s] と加速度 [m/s²]（重力を含む）。向き（orientation）は使わない | ✅ 周期は要確認 |
| `/gnss/best` | sensor_msgs/NavSatFix | `gnss_link` | 5〜10 Hz ❓ | gnss_fix | 位置推定、記録 | **有効な測位すべて**（RTK Fix・Float・単独）。未測位は `status = -1`。精度は下の約束 | 🔶 |
| `/gnss/quality` | std_msgs/UInt8 | — | `/gnss/best` と同じ | gnss_fix | 位置推定、経路計画、記録、LoRa | GGA の Fix quality と同じ番号：0 未測位／1 単独／2 DGPS・SBAS／4 RTK Fix／5 RTK Float。CLAS で Fix のときも 4 | 🔶 |
| `/camera/image` | sensor_msgs/Image | `camera_optical` | 15〜30 Hz（ソフトは 5 Hz に間引く） | カメラドライバ | マーカー検出 | mono8 / bgr8 / rgb8 | ❓ カメラ未定 |
| `/camera/camera_info` | sensor_msgs/CameraInfo | 同上 | 画像と同じ | カメラドライバ | マーカー検出 | 焦点距離・ゆがみ（カメラの校正で求める） | ❓ |

### GNSS の約束（`gnss_adapter` をなくすため）

いまは gnss_fix の出力（`/gnss`・`/gnss/fix`・`/gnss/clas` の 3 本、frame_id `gps_link`）を、ソフト側の `gnss_adapter` で直している。
下の形でドライバから直接出してもらえれば、`gnss_adapter` は消す。

| 項目 | 約束 | 状態 |
| --- | --- | --- |
| frame_id | `gnss_link`（URDF のアンテナの座標系）。パラメーターで変えられるとよい | 🔶 |
| `status.status` | 未測位 −1、単独 0、SBAS 1、RTK（Fix・Float）2。Fix と Float の区別は `/gnss/quality` で | 🔶 |
| 精度 `position_covariance` | ENU の順（東・北・上）[m²]。NAV-COV があればそのまま、なければ HDOP から概算（例 水平 1σ = HDOP × 測位の種類ごとの値）。**0 や UNKNOWN は出さない** | 🔶 |
| 上限・下限 | 受信機が楽観的すぎる値（例 1σ < 1 cm）は出さない（ソフト側では 1σ を 1 cm 以上にそろえる） | 🔶 |
| 3 本に分けたトピック | 残しても構わない（確認・記録用）。位置推定は読まない | 🔶 |
| 時刻 | `header.stamp` は受信した時刻（Jetson の時計）。GNSS の時刻は使わない | 🔶 |

アンテナの位置は URDF の `gnss_link`（8 章）。

## 5. マイコン ⇄ Jetson（ROS のトピック）

マイコンとの通信ノード（Jetson 側、未作成）が、次のトピックとマイコンの通信を相互に変換する。

| トピック | 型 | 向き | 周期 | 中身・約束 | 状態 |
| --- | --- | --- | --- | --- | --- |
| `/wheel/command` | sensor_msgs/JointState | Jetson → マイコン | 20 Hz で送り続ける | `name = [left, right]`、`velocity` = **車輪の軸**（減速後）の目標の回転の速さ [rad/s]。前後の輪は同じ値 | ✅ |
| `/wheel/state` | sensor_msgs/JointState | マイコン → Jetson | 20〜50 Hz 🔶 | `name = [front_left, rear_left, front_right, rear_right]`。`position` = 車輪の軸の累積角 [rad]、`velocity` = 回転の速さ [rad/s]、`effort` = モーター電流 [A]。名前に left / right が入っていれば 2 輪でもよい | ✅ |
| `/drive/battery` | sensor_msgs/BatteryState | マイコン → Jetson | 1 Hz | `voltage` [V]（24 V LiFePO4）。残量が出せれば `percentage`（0〜1） | ✅ |
| `/estop/active` | std_msgs/Bool | マイコン → Jetson | 変わったときすぐ ＋ 1 秒ごと | 緊急停止中なら true | ✅ |
| `/drive/fault` | std_msgs/String | マイコン → Jetson | 変わったときすぐ | 異常（過電流・通信途絶・エンコーダ異常など）。なければ空 | 🔶 |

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
| RoboClaw を直接つなぐ場合 | マイコンを挟まず、Jetson から RoboClaw のパケットで制御（そのときは通信が切れたときの停止を RoboClaw の機能で） | |

## 7. 機能どうしのトピック（ソフトの中）

ソフトの中の機能の境目。ハード側で作る必要はないが、動作確認・記録のときに見る。

| トピック | 型 | 座標系 | 周期 | 送り手 | 受け手 | 中身 | 状態 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `/odometry/local` | nav_msgs/Odometry | `odom` → `base_link` | 30 Hz | 位置推定 | 経路計画 | なめらかな位置・速さ（跳ばないが、少しずつずれる） | ✅ |
| `/odometry/global` | nav_msgs/Odometry | `map` → `base_link` | 30 Hz | 位置推定 | 経路計画、ミッション、記録 | GNSS で補正した位置（`map` の原点はスタート地点、ENU） | ✅ |
| `/gps/filtered` | sensor_msgs/NavSatFix | — | 10 Hz | 位置推定 | 記録、LoRa | 推定位置の緯度経度 | ✅ |
| `/heading/imu` | sensor_msgs/Imu | `base_link` | 10 Hz | 位置推定 | ミッション、記録 | 向き（`orientation`、ENU で東が 0）。向きが決まるまでは出さない | ✅ |
| TF `map`→`odom`→`base_link` | tf2 | — | 30 Hz | 位置推定 | 全部 | 上の 2 つと同じ | ✅ |
| `/wheel/odom` | nav_msgs/Odometry | `odom` → `base_link` | 20 Hz | 駆動 | 位置推定 | 車輪の回転から求めた速さ | ✅ |
| `/wheel/slip` | std_msgs/Float64 | — | — | 位置推定 | 記録 | 空転率（0 = 空転なし） | ✅ |
| `/obstacles/static`・`/obstacles/moving` | sensor_msgs/PointCloud2 | `base_link` | 10 Hz | 障害物検出 | 経路計画 | 止まっている物・動いている物の点 | ✅ |
| `/obstacles/ground`・`/terrain/points` | sensor_msgs/PointCloud2 | `base_link` | 10 Hz | 障害物検出 | 経路計画 | 地面の点・高さの地図の元 | ✅ |
| `/terrain/tilt` | geometry_msgs/Vector3Stamped | `base_link` | 10 Hz | 障害物検出 | 経路計画 | 車体の傾き [rad] | ✅ |
| `/obstacles/stop` | std_msgs/Bool | — | 10 Hz | 障害物検出 | 安全停止、経路計画 | 前 1.5 m に障害物があって止めるべきか | ✅ |
| `/lidar/degenerate` | std_msgs/Bool | — | 10 Hz | 障害物検出 | 位置推定 | 何もない場所で LiDAR オドメトリが当てにならないか | ✅ |
| `/aruco/detections` | sensor_msgs/PointCloud2 | `base_link` | 5 Hz | マーカー検出 | ミッション | 見つけたマーカー（x, y, z, id） | ✅ |
| `/planner/set_waypoints` | nav_msgs/Path | `map` | 変わったとき（latched） | ミッション | 経路計画 | 向かうウェイポイントの列 | ✅ |
| `/planner/keep_in` | geometry_msgs/PolygonStamped | `map` | 変わったとき（latched） | ミッション | 経路計画 | 出てはいけない範囲（走行可能領域） | ✅ |
| `/planner/waypoints` | nav_msgs/Path | `map` | 変わったとき | 経路計画 | ミッション | まだ着いていないウェイポイント | ✅ |
| `/cmd_vel_nav` | geometry_msgs/Twist | `base_link` | 10 Hz | 経路計画 | 安全停止 | 速度指令（安全停止の前） | ✅ |
| `/cmd_vel` | geometry_msgs/Twist | `base_link` | 10 Hz | 安全停止 | 駆動、位置推定、記録 | 安全停止を通った速度指令 | ✅ |
| `/mission/status` | std_msgs/String | — | 変わったとき（latched） | ミッション | 記録、LoRa | ミッションの状態 | ✅ |
| `/mission/command` | std_msgs/String | — | 必要なとき | LoRa 通信 | ミッション | `start`／`pause`／`resume`／`abort`。`start` が来るまで走り出さない | 🔶 未実装 |
| `/control_mode` | std_msgs/String | — | 変わったとき | ミッション（予定） | 記録 | 運転の種類（`auto`／`remote` など） | 🔶 |

制御履歴（大会提出用）は `control_history_node` が 2 Hz で CSV に書く（時刻・位置・方位・指令・測位の状態）。

## 8. 座標系と取付位置（TF）

基準 `base_link`：**左右の車輪の軸の中央**、高さは車軸の高さ。値は URDF（`rover/trc_description/urdf/rover.urdf.xacro`）に書く。
**いまの値はすべて仮**。機体ができたら実測してほしい（GNSS は cm 単位で効く）。

| 座標系 | 親 | いまの仮の値 x, y, z [m] / 向き | 測ってほしいこと | 状態 |
| --- | --- | --- | --- | --- |
| `gnss_link` | `base_link` | 0.0, 0.0, 0.50 | アンテナ（ANN-MB2）中心の位置 | ❓ |
| `unilidar_lidar` | `base_link` | 0.20, 0.0, 0.40 / 傾きなし | LiDAR の位置と傾き（前に向けて水平に付けるなら傾き 0） | ❓ |
| `unilidar_imu` | `unilidar_lidar` | 0, 0, 0 | L2 の中の IMU の位置（メーカーの値） | ❓ |
| `camera_link`／`camera_optical` | `base_link` | （URDF に未追加） | カメラの位置・向き（下向きの角度） | ❓ |

車体の寸法（`rover/trc_drive/config/drive.yaml`）：

| 項目 | いまの値 | 状態 |
| --- | --- | --- |
| 車輪の半径 | 0.14 m（直径 250〜300 mm を想定） | ❓ |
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

ROS 側では、LoRa 通信ノードが `/mission/command` を出し、状態は各トピック（`/gps/filtered`・`/heading/imu`・`/gnss/quality`・`/mission/status`・`/drive/battery`・`/estop/active`）から集める。
集める手間を減らすなら、ソフト側で 1 本にまとめた `/rover/status`（1 Hz）を出してもよい 🔶。

決めたいこと：
- 緊急停止は LoRa → マイコンに直接届けるか（Jetson を通さない方が確実）、Jetson を通すか
- Wi-Fi との使い分け（大きいデータ・確認用の画面は Wi-Fi）
- ルール改定でコントロールセンターの計算機を使ってよくなったので、地上局で何を計算するか（例：ゴールの画像からの場所の推定）

## 10. ハード担当に決めて・測ってほしいこと（まとめ）

1. GNSS の出力を 4 章の形（`/gnss/best`・`/gnss/quality`、frame_id、精度）にできるか。できれば `gnss_adapter` を消す
2. マイコンとの通信方式と形式（6 章）。RoboClaw を直接つなぐか、マイコンを挟むか
3. マイコンの、指令が途絶えたときの停止時間（案 0.3 秒）、緊急停止の解除の仕方
4. モーターの減速比・エンコーダの分解能、車輪の回る向き（前進を + にそろえる）
5. 車輪の半径、トレッド、ホイールベース、地上高、重さ
6. センサーの取付位置（GNSS アンテナ・LiDAR・カメラ）
7. カメラの機種（解像度・画角）と、本番のマーカーの大きさ
8. GNSS の出力周期
9. 実機 PC の時計合わせの方法、実機の `ROS_DOMAIN_ID`
10. LoRa の緊急停止の経路（マイコン直結か Jetson 経由か）
11. ワークスペースのそろえ方（vcstool の `.repos` でよいか、フォルダ構造）
