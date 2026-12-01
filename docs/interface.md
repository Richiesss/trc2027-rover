# I/F 表（ハード ↔ ソフト）叩き台

ハード担当とソフト担当のあいだで「何を・どの形で・どれくらいの頻度でやりとりするか」をそろえるための表。
**叩き台**なので、「要確認」「未定」の欄を一緒に埋めていく。決まったら この文書とコード（`drive.yaml`・URDF・各ノード）を同時に直す。

- いまの値は、シミュレーター（`fake_sensors_node`）とソフト側のノードが前提にしている値
- 印：✅ 決まっている／🔶 案（ソフト側の希望）／❓ 未定・要確認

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
| 配線 | Jetson の Ethernet は通信系統用に空けておく。センサーは USB ✅ |

## 2. 全体の流れ

```
                    ┌──────────── Jetson（ROS 2） ─────────────────────────────┐
LiDAR L2 ──USB──▶ unilidar_sdk2 ─ /unilidar/cloud, /unilidar/imu ─┐              │
GNSS ─────USB──▶ gnss_fix ─────── /gnss, /gnss/fix, /gnss/clas ───┼▶ 位置推定・   │
カメラ ───USB──▶ カメラドライバ ─ image, camera_info ─▶ ArUco ─────┤  障害物検出・ │
                                                                   │  経路計画     │
                 base_driver ◀── /cmd_vel ◀── 安全停止 ◀───────────┘              │
                    │ ▲                                                            │
     /wheel/command │ │ /wheel/state, /drive/battery, /estop/active               │
                 マイコン通信ノード（未作成）                                      │
                    └───────────────────────────────────────────────────────────┘
                    │ ▲  UART / USB など ❓
                 マイコン（各輪の速度制御・通信が切れたら停止・緊急停止）
                    │ ▲
                 RoboClaw など → モーター ×4（エンコーダ）
LoRa（ES920LR3）⇄ 地上局：開始・停止・緊急停止、状態（ノード未作成）
```

## 3. センサー → ソフト

| トピック | 型 | 座標系（frame_id） | 周期 | 送り手 | 受け手 | 中身・約束 | 状態 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `/unilidar/cloud` | sensor_msgs/PointCloud2 | `unilidar_lidar` | 10 Hz | unilidar_sdk2 | KISS-ICP、障害物検出 | 点群（x, y, z。強度はあれば） | ✅（ドライバの既定） |
| `/unilidar/imu` | sensor_msgs/Imu | `unilidar_imu` | 50 Hz 以上 ❓ | unilidar_sdk2 | EKF、坂の補正（`imu_level`）、障害物検出 | 回転の速さ [rad/s] と加速度 [m/s²]（重力を含む）。向き（orientation）は使わない | ✅ 周期は要確認 |
| `/gnss/clas` | sensor_msgs/NavSatFix | `gps_link` → ソフト側で `gnss_link` に直す | 5〜10 Hz ❓ | gnss_fix | `gnss_adapter` | RTK Fix で、CLAS の補正を使ったもの | ✅ |
| `/gnss/fix` | 同上 | 同上 | 同上 | gnss_fix | `gnss_adapter` | RTK Fix | ✅ |
| `/gnss` | 同上 | 同上 | 同上 | gnss_fix | `gnss_adapter` | RTK Fix 以外（Float は `STATUS_GBAS_FIX`、単独測位など） | ✅ |
| `image` | sensor_msgs/Image | カメラの光学座標系（例 `camera_optical`）❓ | 15〜30 Hz（ソフトは 5 Hz に間引く） | カメラドライバ ❓ | `aruco_detector_node` | mono8 / bgr8 / rgb8 | ❓ カメラ未定 |
| `camera_info` | sensor_msgs/CameraInfo | 同上 | 画像と同じ | カメラドライバ | `aruco_detector_node` | 焦点距離・ゆがみ（カメラの校正で求める） | ❓ |

GNSS について：
- 精度（`position_covariance`）が入っていれば使い、なければソフト側で測位の種類に応じた値で埋める。**入れてもらえるとありがたい** 🔶
- アンテナの位置は URDF の `gnss_link`（6 章）。

## 4. マイコン ⇄ Jetson（ROS のトピック）

マイコンとの通信ノード（Jetson 側、未作成）が、次のトピックとマイコンの通信を相互に変換する。

| トピック | 型 | 向き | 周期 | 中身・約束 | 状態 |
| --- | --- | --- | --- | --- | --- |
| `/wheel/command` | sensor_msgs/JointState | Jetson → マイコン | 20 Hz で送り続ける | `name = [left, right]`、`velocity` = **車輪の軸**（減速後）の目標の回転の速さ [rad/s]。前後の輪は同じ値 | ✅ |
| `/wheel/state` | sensor_msgs/JointState | マイコン → Jetson | 20〜50 Hz 🔶 | `name = [front_left, rear_left, front_right, rear_right]`。`position` = 車輪の軸の累積角 [rad]、`velocity` = 回転の速さ [rad/s]、`effort` = モーター電流 [A]。名前に left / right が入っていれば 2 輪でもよい | ✅ |
| `/drive/battery` | sensor_msgs/BatteryState | マイコン → Jetson | 1 Hz | `voltage` [V]（24 V LiFePO4） | ✅ |
| `/estop/active` | std_msgs/Bool | マイコン → Jetson | 変わったときすぐ ＋ 1 秒ごと | 緊急停止中なら true | ✅ |

役割分担（決定済み）：
- **Jetson**：`/cmd_vel`（前進の速さ [m/s]・回る速さ [rad/s]）を左右の車輪の速さに直して送る。指令が 0.5 秒来なければ 0 を送る
- **マイコン以下**：各輪の速度のフィードバック制御（PID など）、**Jetson からの指令が 0.3 秒途絶えたら停止** 🔶、緊急停止（目標を 0 にする）
- 緊急停止中も Jetson は動き続ける（経路計画は止まって待つ）

## 5. マイコンとの通信方式（ROS の外）❓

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

## 6. 座標系と取付位置（TF）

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

## 7. LoRa・地上局 ❓

ノードは未作成。ソフト側の案 🔶：

| 向き | 中身 | 頻度 |
| --- | --- | --- |
| 地上局 → ローバー | 開始、一時停止、再開、緊急停止、緊急停止の解除 | 必要なとき（届いたことを返す） |
| ローバー → 地上局 | 時刻、緯度経度、向き、測位の状態（RTK Fix など）、ミッションの進み具合（何番目の CP か）、電源電圧、緊急停止中か | 1 秒ごと、数十バイト以内 |

決めたいこと：緊急停止は LoRa → マイコンに直接届けるか（Jetson を通さない方が確実）、Jetson を通すか。Wi-Fi との使い分け。

## 8. ソフト内部の主なトピック（参考）

ハード側で作る必要はない。動作確認・記録のときに見る。

| トピック | 型 | 中身 |
| --- | --- | --- |
| `/cmd_vel_nav` | geometry_msgs/Twist | 経路計画の速度指令（安全停止の前） |
| `/cmd_vel` | geometry_msgs/Twist | 安全停止を通った速度指令（`base_driver` へ） |
| `/wheel/odom` | nav_msgs/Odometry | 車輪の回転から求めた速さ |
| `/odometry/local`・`/odometry/global` | nav_msgs/Odometry | 推定した位置（odom 座標・map 座標） |
| `/gps/filtered` | sensor_msgs/NavSatFix | 推定した緯度経度 |
| `/gnss/quality` | std_msgs/UInt8 | 測位の状態（0 なし／1 単独／2 DGPS／4 RTK Fix／5 RTK Float） |
| `/obstacles/stop` | std_msgs/Bool | 前に障害物があって止めるべきか |
| `/aruco/detections` | sensor_msgs/PointCloud2 | 見つけたマーカー（base_link 基準、x, y, z, id） |
| `/mission/status` | std_msgs/String | ミッションの状態 |

制御履歴（大会提出用）は `control_history_node` が 2 Hz で CSV に書く（時刻・位置・方位・指令・測位の状態）。

## 9. ハード担当に決めて・測ってほしいこと（まとめ）

1. マイコンとの通信方式と形式（5 章）。RoboClaw を直接つなぐか、マイコンを挟むか
2. マイコンの、指令が途絶えたときの停止時間（案 0.3 秒）、緊急停止の解除の仕方
3. モーターの減速比・エンコーダの分解能、車輪の回る向き（前進を + にそろえる）
4. 車輪の半径、トレッド、ホイールベース、地上高、重さ
5. センサーの取付位置（GNSS アンテナ・LiDAR・カメラ）
6. カメラの機種（解像度・画角）と、本番のマーカーの大きさ
7. GNSS の出力周期と、精度（covariance）を出せるか
8. 実機 PC の時計合わせの方法、実機の `ROS_DOMAIN_ID`
9. LoRa の緊急停止の経路（マイコン直結か Jetson 経由か）
