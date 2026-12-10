# ROS 2 Jazzy を直接使う開発手順（JetPack 7 / Ubuntu 24.04）

開発用機 `trc-dev`・本番機（どちらも JetPack 7 / Ubuntu 24.04 / ROS 2 Jazzy）で、 `rover/` のパッケージをビルドして動かす手順です。
Ubuntu 24.04 の PC でも同じ手順で使えます。

## パッケージ構成

各パッケージは別々のリポジトリ（`https://github.com/Richiesss/<パッケージ名>`）で、`rover.repos` でそろえます（作業の流れは 2 章の後ろ）。
GNSS のドライバはハード担当の [gnss_fix](https://github.com/tikutikuwa/gnss_fix)、受信機の設定スクリプト（測位周期・CLAS の確認）は `sandbox/gnss/`。前の簡易 GNSS ノード `trc_gnss` は使わなくなったのでやめた（リポジトリはアーカイブ）。

| パッケージ | 役割 |
| --- | --- |
| `trc_localization` | 位置推定：robot_localization（2段の EKF + navsat_transform）の設定、向きの初期化 `heading_init`、GNSS の整形 `gnss_adapter` など |
| `trc_sim` | 実機なしで試すためのシミュレーター `fake_sensors_node`（実機と同じトピックを出す）と、表示・試験用のノード |
| `trc_description` | センサの取付位置（URDF / TF）。**値は仮なので、機体ができたら実測して書き換える** |
| `trc_logging` | 大会提出用の制御履歴（時刻・位置・方位・制御指令）を CSV に記録する `control_history_node` |
| `trc_telemetry` | 車体状態の集約：地上局へ送る状態をまとめる `telemetry_node`（`/telemetry/state`） |
| `trc_perception` | 周辺認識：LiDAR の点群から地面を除いて障害物を検出する `obstacle_detector_node`、ArUco の検出 |
| `trc_navigation` | 走行計画・追従：障害物をよけて目標へ向かう経路計画 `local_planner_node`（A* + DWA）、前方が塞がったら前進を止める `safety_stop_node`（`/cmd_vel_auto` を出す）、緯度・経度のチェックポイントを回る `mission_node` |
| `trc_drive` | 走行モード管理・駆動指令の選択・手動操作（`/cmd_vel` の送り手） |
| `trc_wheel` | MCU ブリッジの Jetson 側 `base_driver_node`：速度指令 → 左右の車輪、車輪のエンコーダ → `/wheel/odometry`（寸法は `config/drive.yaml`） |
| `trc_msgs` | 独自メッセージ（`DriveMode`・`RoverState`） |
| `trc_bringup` | 各機能の launch を組み合わせる起動ファイル（シミュレーター `sim_test`、実機の `sensors`・`localization`・`navigation`、rosbag の記録） |

機能（パッケージ）どうしはトピックだけでつなぎ、ほかの機能のファイルを import しません（決まりは `docs/interface.md` の 2 章。
`python3 -m pytest -q rover tests` の `tests/test_module_boundaries.py` で自動的に確かめます）。各機能の launch はそのパッケージの `launch/` にあります
（例 `ros2 launch trc_perception perception.launch.py`、`ros2 launch trc_drive command.launch.py`）。

```
L2 ─► unilidar_sdk2 ─► /unilidar/cloud, /unilidar/imu
                              │
                              ▼
                    LiDARオドメトリ（KISS-ICP など）─► /localization/lidar/odom ─┐
                                                                    ▼
simpleRTK2B ─► gnss_fix ─► /gnss/best, /diagnostics ─► gnss_adapter ─► /localization/gnss/checked ─► heading_init ─► navsat_transform ─► ekf_map ─► /localization/odometry/global
                                                                    ▲                      （map 座標の位置）
                                         /unilidar/imu ─► ekf_odom ─┘ ─► /localization/odometry/local
（/unilidar/imu の代わりに外付けジャイロ /gyro/imu も使える：yaw_rate_source:=gyro）
```

## 1. ROS 2 と道具の確認（初回のみ）

```bash
ls /opt/ros                                   # jazzy と出ればOK
echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc
source ~/.bashrc

sudo apt update
sudo apt install -y python3-colcon-common-extensions python3-rosdep python3-serial \
  ros-jazzy-robot-localization ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  ros-jazzy-rosbag2-storage-mcap
sudo rosdep init 2>/dev/null || true           # 2回目以降はエラーになるが問題ない
rosdep update
```

**通信の範囲を決める（重要）**：何も設定しないと、ROS 2 は同じネットワーク（大学の LAN など）にいる他の機体のノードと自動でつながり、
他人のロボットの `/gnss/fix` などが混ざります（実際に、別の機体の `/gnss_node` が見えて、試験結果がおかしくなったことがある）。
チーム専用のドメイン ID を決め、開発中は同じ機体の中だけで通信するようにします。

```bash
echo 'export ROS_DOMAIN_ID=27' >> ~/.bashrc                      # チーム共通の番号
echo 'export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST' >> ~/.bashrc  # 同じ機体の中だけでつながる
source ~/.bashrc
ros2 daemon stop
```

ドメイン ID は 2 つを使い分けます。

| 番号 | 使う場面 |
| --- | --- |
| 27 | チーム共通。本番機・ハード担当のノードとつなぐとき（`~/.bashrc` に書く） |
| 28 | trc-dev で自分のシミュレーター・シナリオ試験を回すとき。ハード担当のノード（foxglove_bridge など）と混ざらないようにする。VS Code のターミナルと夜間の回帰試験では自動で 28 になる |

本番用 Jetson など、別の機体と通信させたいときは `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` にし、両方の機体で同じ `ROS_DOMAIN_ID` にします。
`ros2 node list` に身に覚えのないノードが出たら、まずこの設定を確認してください（`ros2 node list --no-daemon` で、その時点で実際に見えているノードだけを表示できる）。

GNSS をつなぐ機体では、シリアルポートの権限も付けておきます（反映には再ログイン）。

```bash
sudo usermod -aG dialout $USER
```

## 2. ビルド

リポジトリのフォルダがそのまま ROS 2 のワークスペースになります（`rover/` の中のパッケージを自動で探します）。
機能（パッケージ）は**それぞれ別のリポジトリ**（`rover.repos` に一覧）なので、最初に vcstool で `rover/` に取ってきます。

```bash
sudo apt install python3-vcstool                    # 初回だけ
cd ~/trc2027/trc2027-rover
vcs import rover < rover.repos                      # 各機能のリポジトリを rover/trc_* に clone（初回）
vcs pull rover                                      # 2 回目からは、まとめて最新に
rosdep install --from-paths rover --ignore-src -y   # 足りない依存を入れる
colcon build --symlink-install
source install/setup.bash
```

毎回 `source` しなくて済むように：

```bash
echo '[ -f ~/trc2027/trc2027-rover/install/setup.bash ] && source ~/trc2027/trc2027-rover/install/setup.bash' >> ~/.bashrc
```

### 機能のリポジトリでの作業の流れ

`rover/trc_*` はそれぞれ独立した git リポジトリです（trc2027-rover は docs・scripts・`rover.repos`・機能をまたぐ試験 `tests/` を持つ「まとめ役」）。

```bash
vcs status rover                                    # どのリポジトリに変更があるか
cd rover/trc_localization && git switch -c feature/xxx   # 直す機能のリポジトリでブランチを切る
# … 直して、python3 -m pytest -q rover tests を通す …
git push -u origin feature/xxx && gh pr create      # その機能のリポジトリに PR
```

- 1 つの機能を直すときは、その機能のリポジトリだけを触る。トピック名・型を変えるときだけ、trc2027-rover の `docs/interface.md` と使う側のリポジトリにも PR を出す
- 各リポジトリの PR では、GitHub Actions が「ほかの機能は main、自分だけ PR の版」でビルド・全試験をする（`.github/workflows/test.yml`）
- 機能を足すときは、GitHub にリポジトリを作って `rover.repos` に 1 項目足す
- **分ける前（2026-12-10 より前）に clone した人**：先に `git pull`、そのあと `vcs import rover < rover.repos`。
  逆の順番（または古い版を取り出したあと pull）だと、git が「もう管理しないファイル」として `rover/trc_*` の中身を消す。
  消えたら各リポジトリの履歴から戻せる：`vcs custom rover --git --args restore .`

テスト（NMEA の解析と向きの計算）：

```bash
colcon test && colcon test-result --verbose
```

## 3. 実機なしで位置推定を試す

にせのセンサ（`fake_sensors_node`）で、位置推定の一式が動くか確認できます。ターミナルを2つ使います。

```bash
# ターミナル1
ros2 launch trc_bringup localization.launch.py

# ターミナル2（にせのローバーが北向きにスタートし、12秒まっすぐ進んでから曲がる）
ros2 run trc_sim fake_sensors_node
```

ターミナル1に次のように出れば、GNSS とオドメトリから向きが決まっています。

```
[heading_init]: 向きが決まりました: 東から反時計回りに 90.x 度（オドメトリとのずれ 89.x 度）
```

推定位置（`/localization/gps/filtered`）と本当の位置（`/sim/truth`）を見比べられます。

```bash
ros2 topic echo /localization/gps/filtered --field latitude
ros2 topic echo /sim/truth --field latitude
```

スタートの向きを変えて試す：`ros2 run trc_sim fake_sensors_node --ros-args -p heading_deg:=200.0`

### ダミーの点群で、LiDAR オドメトリまで試す

`fake_sensors_node` は、支柱・岩・砂山を置いた仮想フィールドを、ローバーから見た点群（`/unilidar/cloud`）も出せます。
これを KISS-ICP に入れて、「点群 → LiDAR オドメトリ → GNSS との融合」まで一通り試せます。
先に「4. 実機のセンサを動かす」の手順で KISS-ICP をビルドしておきます。

```bash
source ~/trc2027/deps_ws/install/setup.bash          # KISS-ICP
source ~/trc2027/trc2027-rover/install/setup.bash
ros2 launch trc_bringup sim_test.launch.py
```

別のターミナルで、推定位置と本当の位置を見比べます（小数点以下 6 桁目まで揃えば数 cm の誤差）。

```bash
ros2 topic echo /localization/gps/filtered --field latitude
ros2 topic echo /sim/truth --field latitude
```

GNSS が途切れたときに、LiDAR オドメトリだけで位置を保てるかも試せます（25 秒後から 10 秒間 GNSS を止める）。

```bash
ros2 launch trc_bringup sim_test.launch.py gnss_outage_start:=25.0 gnss_outage_duration:=10.0
```

開発環境での結果（2026/11/26）：

| 条件 | 推定位置の誤差（平均 / 最大） |
| --- | --- |
| 通常（GNSS は RTK Fix 相当） | 3.1 cm / 8.3 cm |
| GNSS を 10 秒止めた区間 | 5〜6 cm（LiDAR オドメトリで保てた。GNSS が戻ると元に戻る） |

> **わかったこと**：地面の点が「LiDAR に対していつも同じ位置」に見えると、KISS-ICP はローバーが止まっていると誤認しました（4.9 m 進んだのに 0.7 m と推定）。
> 実際のフィールドも、平らで目印の少ない砂地では LiDAR オドメトリが弱くなるおそれがあります。GNSS と IMU で補う構成にしているのはこのためです。
> 実機でも、開けた場所での LiDAR オドメトリの精度を早めに確認しておくこと。

### シミュレーションを画面で見る（Mac のブラウザから）

`sim_test.launch.py` は `foxglove_bridge`（ポート 8765）も起動します。trc-dev に画面がなくても、Mac のブラウザで 3D 表示できます。

スクリプトを使うと、前回のノードの止め忘れ確認・環境の読み込み・ログ保存（`~/trc2027/logs/sim_<日時>.log`）までまとめて行います。

```bash
# trc-dev
./scripts/sim_view.sh                           # launch の引数もそのまま渡せる（例: gnss_outage_start:=25.0）
./scripts/sim_view.sh --stop                    # 残っているノードを止めるだけ

# Mac（リポジトリを clone した場所で）
./scripts/foxglove_tunnel.sh                    # ポート転送して Foxglove を開く
```

> 前回の `sim_test` などが別のターミナルで動いたままだと、古い TF が混ざって推定が NaN になります。`sim_view.sh` は起動前にこれを見つけて止めます。

手で行う場合：

```bash
# trc-dev（初回のみ）
sudo apt install ros-jazzy-foxglove-bridge

# Mac：ポート 8765 を trc-dev に転送（このターミナルは開いたままにする）
ssh -N -L 8765:localhost:8765 trc-dev
```

Mac のブラウザで [Foxglove](https://app.foxglove.dev)（無料アカウント）を開き、「Open connection」→「Foxglove WebSocket」→ `ws://localhost:8765` に接続します。
（Lichtblick でも同じ手順で接続できるはずですが、foxglove_bridge 3.x の新しい通信方式に未対応の版だとつながりません。つながらなければ Foxglove を使う）

表示の設定：

| パネル | 設定 | 見えるもの |
| --- | --- | --- |
| 3D | Display frame を `map` | 下の全部 |
| 3D | `/sim/world` | 仮想フィールド（支柱・岩・壁・地面）。灰色の点 |
| 3D | `/unilidar/cloud` | LiDAR が今見ている点群（ローバーと一緒に動く） |
| 3D | `/sim/truth_path` | 本当の軌跡 |
| 3D | `/sim/localization_path` | 推定した軌跡（これが本当の軌跡に重なれば OK） |
| 3D | `/sim/gnss_path` | GNSS の測位点（GNSS を止めた区間は途切れる） |
| 3D | TF | `map → odom → base_link → lidar_link` の座標軸 |
| Plot | `/sim/position_error.data` | 推定位置の誤差 [m]。0.1 以下なら 10 cm 以内 |

確認ポイント：

- `/unilidar/cloud` の点が `/sim/world` の支柱や岩にぴったり重なる → LiDAR オドメトリと向きの推定が合っている
- `/sim/localization_path` が `/sim/truth_path` に重なる → 位置推定が合っている
- `gnss_outage_start:=25.0` で起動すると、`/sim/gnss_path` が途切れても `/sim/localization_path` が本当の軌跡に沿って伸び続ける

画面が不要なときは `foxglove:=false` で bridge を起動しません。

### 障害物を見つけて止まる

`sim_test` は障害物検出（`obstacle_detector_node`）と安全停止（走行計画・追従の `safety_stop_node`）も起動します。
にせのローバーは速度指令（`/cmd_vel`）で動き、指令は次の順に流れます。

```
scripted_driver（決まった道筋：直進 12 秒 → 左に曲がり続ける）
   │ /navigation/cmd_vel_nav
   ▼
safety_stop ◀── /perception/obstacles/stop ── obstacle_detector ◀── /unilidar/cloud
   │ /cmd_vel_auto（前方に障害物があれば前進を 0 に。回転・後退は通す）
   ▼
cmd_selector（駆動指令の選択。走行モードが AUTO なら通す）
   │ /cmd_vel
   ▼
fake_sensors（にせのローバー）
```

```bash
./scripts/sim_view.sh obstacle_ahead:=6.0                 # 6 m 先に岩。手前で止まり、曲がる指令が来たら向きを変えて避ける
./scripts/sim_view.sh obstacle_ahead:=6.0 safety:=false   # 止めずに通り抜ける（比べる用）
```

6 m 先に岩を置いたときの動き（2026/11/26、開発環境）：

| 時刻 | 動き |
| --- | --- |
| 0〜9 秒 | 直進。前方の距離が 0.5 m/s で縮む |
| 約 9 秒 | 岩の 1.5 m 手前（ローバーは 3.7 m 進んだ所）で停止 |
| 12 秒 | 運転手が「曲がれ」を出す → 前進は止めたまま、その場で向きを変える |
| 約 15 秒 | 前方が 1.8 m 以上空いたので前進を再開。岩をよけて走り続ける |

| トピック | 中身 |
| --- | --- |
| `/perception/obstacles/points` | 障害物とみなした点（Foxglove では赤など目立つ色に） |
| `/perception/obstacles/ground` | 地面とみなした点 |
| `/perception/obstacles/corridor` | 前方の帯（幅 1 m・長さ 5 m）。緑：空いている／赤：止まるべき |
| `/perception/obstacles/front_distance` | 帯に入った障害物までの距離 [m]（何もなければ 5.0） |
| `/perception/obstacles/stop` | 1.5 m より近いと true。一度止まったら 1.8 m より空くまで true（ばたつき防止） |
| `/navigation/safety/active` | 安全停止が前進を止めているとき true |

地面の見分け方：水平面を 40 cm 四方のマスに分け、周りのマスの一番低い点から地面の高さを求めます（勾配 30 % までは坂として許す）。そこから 15 cm 以上高い点が障害物です。
仮想フィールドでの結果：20 m 以内の障害物の点を 96 % 以上検出、地面を障害物と間違えたのは 0 %。処理は 1 回 数 ms。

安全停止は、障害物の情報が 0.5 秒以上来ないときも前進を止めます（障害物検出が落ちたときに走り続けないように）。

> 実機でも同じ流れです（経路計画 → `/navigation/cmd_vel_nav` → 安全停止 → `/cmd_vel_auto` → 駆動指令の選択 → `/cmd_vel`）。駆動指令の選択は `command.launch.py` で起動します（下の「駆動指令の選択と手動操作」）。
> 取付位置（URDF）が合っていないと地面が傾いて見えて誤検出が増えます。本番の砂山や段差でしきい値（`height_threshold`、`max_slope`）の調整も必要です。

### 障害物をよけて目標へ向かう

`sim_test` の運転手は、既定で経路計画（`trc_navigation/local_planner_node`）です。目標（ウェイポイント）へ向かって、障害物をよけながら進みます。

```bash
./scripts/sim_view.sh                                         # 18 m 先（途中に長い壁）へ
./scripts/sim_view.sh 'waypoints:=18,-10;18,0;0,-10;0,0'      # 4 地点を回る
./scripts/sim_view.sh driver:=script obstacle_ahead:=6.0      # これまでの決まった道筋（止まるだけ）
```

ウェイポイントは map 座標です（原点はスタート地点、x はスタート時の前方、y は左）。Foxglove の 3D パネルの「Publish pose」で `/navigation/goal_pose` に送ると、その場で目標を変えられます。

2 段構えで動きます。

1. **地図の上で道筋を探す（1 秒ごと）**：見つけた障害物を map 座標の格子地図（25 cm 四方）に書きため、A* で目標までの道筋を探す。障害物はローバーの半径＋余裕（0.7 m）だけ太らせ、近くは通りにくくして真ん中を通る。地面が見えたマスは記録を減らすので、位置のずれで間違って書いた障害物は消えていく
2. **目の前をよけて進む（10 Hz）**：道筋の 2 m 先を目指して、DWA で「速さ × 曲がり方」の候補を 4 秒先まで予測し、障害物に近づく・安全停止に引っかかるものを捨てて、進み具合・向き・余裕・速さの点数で選ぶ

前が塞がっているとき（安全停止がかかったときを含む）は、その場で同じ向きに回り、前が 1.8 m 以上空いた状態が続いてから進み始めます。

| トピック | 中身 |
| --- | --- |
| `/navigation/planner/global_path` | 地図の上で探した道筋（map） |
| `/navigation/planner/map` | 障害物の地図（OccupancyGrid、map） |
| `/navigation/planner/trajectory` | DWA が選んだ動きの予測（base_link） |
| `/navigation/planner/waypoints` | 残りのウェイポイント |

trc-dev での結果（2026/11/26）：4 地点（約 60 m）を約 3 分で回り切り、安全停止は 1 回。

> 注意：開発用サンドボックス（2 コア）では KISS-ICP の処理が 1〜2 秒遅れ、その場での回転が多いと `/localization/odometry/global` の向きが大きくずれることがあった（GNSS を外すと起きない）。trc-dev では問題なく走れているが、実機の Jetson でも CPU に余裕があるか確認すること。

### 自律ミッション：緯度・経度のチェックポイントを回る

大会の自律ミッション（競技説明編 1.2）では、チェックポイントは **2 本の ArUco マーカーを結んだ線分**で、**機体全体が線分を跨ぎ切る**と通過になります。
マーカーの座標は対応表（csv：`id, 緯度, 経度`）で配られます（各チーム 1 組だけ。他は「おおよその領域」）。エントリー部門は、人が座標をもとに通過目標点を設定して回ってよいことになっています。

`mission_node`（trc_navigation）がミッションファイルを読み、次の順に動きます。

1. スタート直後はまっすぐ 4 m 進む（向きの初期化 `heading_init` が RTK で 3 m 走るのを待つ）
2. 向きが決まったら、navsat_transform の `fromLL` サービスで緯度・経度を map 座標に直す（位置推定と同じ変換）
3. チェックポイントは、線分の中点を垂直に横切る「手前の点」（線分の 2 m 手前）と「奥の点」（機体の半分 0.6 m + 1.0 m 先）にする
4. 経路計画に渡し、進み具合を `/navigation/mission/status` に出す（制御履歴の `mission_status` 列にも残る）

ミッションファイルの例：`rover/trc_bringup/config/missions/example.yaml`

```yaml
markers_csv: markers.csv          # 運営の対応表（このファイルからの相対パスでもよい）
route:
  - checkpoint: [2, 5]            # 対応表の ID 2 と ID 5 を結ぶ線分
    name: CP1
  - checkpoint:                   # 対応表にないマーカーは、推定した座標を書く
      a: [35.536850, 134.210700]
      b: [35.536830, 134.210750]
    name: CP2
  - latlon: [35.536784, 134.210739]
    name: 最後の地点
```

```bash
# シミュレーター（マーカーの柱を立てた配置 checkpoints）
python3 scripts/make_sim_mission.py ~/trc2027/missions/sim          # 対応表とミッションファイルを作る
./scripts/sim_view.sh layout:=checkpoints mission:=$HOME/trc2027/missions/sim/mission.yaml

# 実機（センサ・LiDAR オドメトリ・位置推定を起動したあと）
ros2 launch trc_bringup navigation.launch.py mission:=$HOME/trc2027/missions/day1.yaml
```

Foxglove では `/navigation/mission/markers`（チェックポイントの線分・マーカー・ウェイポイント）と `/navigation/mission/status` を表示すると分かりやすい。

> 注意
> - 対応表の座標の測地系は資料に書かれていない。GNSS と同じ（WGS84 系）として扱っている。数十 cm 違うと跨ぎ切れないことがあるので、運営に確認すること
> - マーカーの間が 1.6 m より狭いと警告を出す（ローバーの幅＋余裕が通れない）
> - 位置の分からないマーカー・ゴールは、カメラで探せる（下の「マーカーをカメラで探す」）

### 色々な状況を試す（シナリオ試験）

GNSS の劣化、LiDAR の途切れ、狭いすき間や袋小路などを順に自動で走らせ、結果を表にまとめます。
1 つ 1〜5 分、全部で 35〜45 分かかります（画面は出さない）。

```bash
./scripts/run_scenarios.sh                     # 全部
./scripts/run_scenarios.sh --only gap,narrow   # 一部だけ
./scripts/run_scenarios.sh --list              # 一覧
```

| シナリオ | 内容 | 合格の目安 |
| --- | --- | --- |
| `baseline` | RTK Fix のまま 18 m 先へ（途中に長い壁） | 到着・接触なし・位置誤差 0.5 m 以下 |
| `heading_200` | スタートの向きが南西 | 同上 |
| `gnss_outage_30` | GNSS が 15 秒後から 30 秒途切れる | 位置誤差 1.0 m 以下 |
| `gnss_float` | 10 秒後から 40 秒 RTK Float（誤差 30 cm） | 位置誤差 1.0 m 以下 |
| `gnss_single` | 10 秒後から 30 秒 単独測位（誤差 2.5 m） | 位置誤差 3.0 m 以下 |
| `gnss_jump` | 25 秒後に 1 回だけ 5 m 跳ぶ（RTK Fix のふり＝マルチパス） | 位置誤差 1.0 m 以下 |
| `lidar_drop` | LiDAR が 20 秒後から 3 秒止まる | 到着 |
| `imu_bias` | IMU の回転の速さが 0.01 rad/s ずれている | 到着 |
| `gap` | 幅 2.0 m のすき間を抜ける | 到着・接触なし |
| `narrow` | すき間 1.0 m（通れない）→ 壁の端を回る | 到着・接触なし |
| `dead_end` | まっすぐ行くと袋小路（U 字）→ 回り込む | 到着・接触なし |
| `clutter` | 岩の間を抜ける | 到着・接触なし |
| `square` | 4 地点を回る（約 60 m） | 到着 |
| `checkpoints` | 緯度・経度のチェックポイント 2 つ（真横・斜め）を跨ぎ切って最後の地点へ | 到着・両方を跨ぎ切る |
| `checkpoints_h200` | 同じコースを、スタートの向き 東から 200° で | 同上 |
| `sand_dunes` | 砂地：登れる砂丘（13° ほど）を 2 つ越える（空転 15 %） | 到着 |
| `sand_steep` | 砂地：登れない急な砂丘（40°）が通り道をふさぐ | 到着・転倒しない |
| `sand_pit` | 砂地：通り道に深さ 1 m のくぼみ（崖のふち） | 到着・転落しない |
| `sand_trap` | 砂地：見た目では分からないやわらかい砂にはまる | 抜け出して到着 |
| `sand_dust` | 砂地：舞い上がる砂（1 スキャンに平均 3 塊） | 到着・安全停止 3 回以下 |
| `sand_bare` | 砂地：周りに何もない模様のない砂地で GNSS が 30 秒途切れる | 位置誤差 1.0 m 以下 |
| `sand_course` | 砂地：砂丘・空転・舞う砂の中でチェックポイント 2 つ | 到着・両方を跨ぎ切る |
| `trc_entry` | 本番想定のコース：チェックポイント 4 つ → ゴール | 到着・4 つとも跨ぎ切る・フィールドから出ない |
| `trc_full` | 同じコースで、斜面ゾーンの台地の上の俯瞰撮影地点に寄る | 同上 |
| `trc_auto` | 同じ寄り道を、経由地点なしで（高さの地図からスロープを見つける） | 同上 |
| `trc_shuffled` | 順番をばらばらに書いたミッションを、`order: auto` で並べ替えて回る | 同上 |
| `trc_search` | 座標は CP1 だけ。CP2〜CP4 はおおよその領域、ゴールは ID だけを手がかりにカメラで探す | 同上 |
| `estop` | 走っている途中に 15 秒の緊急停止 | 止まっている間に動かない・解除後に着く |
| `driver_freeze` | Jetson の駆動ノードが固まる | 指令が止まってから動かない |
| `rover_cross` | ほかのローバーが 9 m 先を左右に往復して横切る | 到着・ほかのローバーと中心どうし 1.0 m 未満にならない |
| `rover_headon` | ほかのローバーが正面から来る | 同上 |
| `rover_parked` | ほかのローバーが通り道に止まっている | 同上 |
| `rover_follow` | 前をゆっくり（0.2 m/s）同じ向きに走るローバーがいる | 同上 |
| `rover_two` | 2 台が別々に横切る | 同上 |
| `rover_fast` | こちらより速い（0.6 m/s）ローバー 2 台が斜めに横切る | 同上 |
| `trc_rovers` | 本番想定のコース（`trc_auto`）を、ほかのチームのローバー 3 台が走る中で | `trc_auto` の条件＋接触しない |

結果は `~/trc2027/logs/scenarios_<日時>/results.md`（表）と `results.csv` に、各シナリオのログと一緒に保存されます。
「接触」は、本当の通り道が障害物にローバーの半径（0.45 m）より近づいたことを表します。

#### 鳥取ローバーチャレンジを想定したコース

競技説明編（付録 1）の自律ミッションをもとに、本番に近いコースをシミュレーターに作りました（`layout:=trc terrain:=trc`）。
実際の配置は当日まで分からないので、寸法と並べ方は想定です。

| 項目 | シミュレーターの想定 | 競技説明編の記述 |
| --- | --- | --- |
| フィールド | 自由設計ゾーン x 2〜47 m・y −25〜25 m に小さな砂山 6 つ | 約 45 m × 50 m の平らな砂場や小規模の砂山 |
| 斜面ゾーン | 左側（y 26 m より奥）。手前の斜面 20°、高さ 2.5 m の台地、東側に 11° のゆるいスロープ | 最大斜度 20 度の斜面と、側面に緩いスロープ |
| スタート | 競技テントの前（map の原点）。テントはスタートの後ろ | 原則として各チームの競技テント前 |
| チェックポイント | 4 つ（CP1〜CP4）。マーカーの間 3.3〜3.5 m、2 つは斜め | 2 本の ArUco マーカーを結んだ線分。機体全体が跨ぎ切ったら通過 |
| マーカーの座標 | CP1 の 1 組だけ配られる想定 | 各チーム 1 組だけ共有。ほかはおおよその領域だけ |
| ゴール | 1 本のマーカー。1.2 m 手前で止まる（触れない） | 1 本のマーカー。座標は共有されず、付近の画像だけ共有。10 m 以内が得点 |
| そのほか | 着陸機（幅 0.9 m・高さ 1 m）、岩 30 個、ほかのチームのマーカー 8 本 | 着陸機・岩・他チームの機体とマーカー |
| 制限時間 | シナリオの時間切れ 30 分 | 30 分 |

```bash
python3 scripts/make_sim_mission.py ~/trc2027/missions/trc --course trc             # CP1〜CP4 → ゴール
python3 scripts/make_sim_mission.py ~/trc2027/missions/trc_full --course trc_full   # CP3 のあと台地の上の俯瞰撮影地点へ
./scripts/sim_view.sh layout:=trc terrain:=trc slip:=0.15 mission:=$HOME/trc2027/missions/trc/mission.yaml
./scripts/run_scenarios.sh --only trc_entry,trc_full    # 採点の目安（CP の数・ゴールまでの距離・残り時間）も出る
```

注意：`trc`〜`trc_shuffled` は、CP2〜CP4 のマーカーとゴールの位置を、シミュレーターの本当の位置で渡しています。
本番と同じく探すのは `trc_search`（下の「マーカーをカメラで探す」）。

急な斜面の扱い：なめらかな 20° の斜面は、これまでの地面の判定（小さな段差を見る）では地面に見えていました。
`obstacle_detector` で、0.8 m 離れた地面との高さの差から勾配を求め、18°（`steep_grade:=0.33`）を超える斜面を障害物にしています。
これで、手前の 20° の斜面を避けて、東側のゆるいスロープから台地に登ります。

#### 高さの地図と、回る順番の自動決定

ローバーは走りながら、自分で地面の高さの地図を作り、それをもとに道筋と回る順番を決めます。

- **高さの地図**（`trc_navigation/elevation_map.py`）：LiDAR の地形の点（地面＋急な斜面、`/perception/terrain/points`）を
  25 cm のマスごとに書きため、地面の高さを覚えます。高さの基準はスタート地点の地面（0 m）。
  ローバー自身の高さは、点群と地図を照らし合わせて求めます（GNSS の高さは使っていません）。
- **通りやすさ**：勾配が 0.30（約 17°、`max_grade`）を超えるマスは通れない、それより緩い坂は急なほど遠回りと数えます
  （`slope_weight`）。見えていないマスは少しだけ高くつきます（`unknown_cost`）。
- **道筋**：A* がこの「かかり具合」の合計が最小の道を選びます。台地へは、20° の正面ではなく 11° のスロープを自分で選びます。
  まわり 15 m の中に道がないときは、フィールド全体（`wide_search_margin` 40 m）で探します。
- **回る順番**：ミッションファイルに `order: auto` と書くと、チェックポイントと地点を回る順番と、チェックポイントを
  どちら側から横切るかを全通り調べ、移動距離が最短になる回り方にします（ゴールは最後。9 個以上は近い順）。

Foxglove では `/navigation/planner/elevation`（カラーモード「z」で地形の高さ）と `/navigation/planner/map`（80 = 急すぎて通れない、
1〜25 = 坂の通りにくさ）で、ローバーが覚えた地形が見えます。

注意：回る順番は、決める時点では直線距離で比べています（スタート直後はまだ地図がほとんどないため）。
斜面の向こうの地点を順番の途中に入れると、実際には回り込みが必要で遠くなることがあります。

#### 乱数で作るコース（調整しすぎを防ぐ）

本番想定のコース（`trc`）は 1 つだけなので、そこで調整した値がほかの配置でも通用するかは分かりません。
`layout:=random course_seed:=N` で、同じ決まりのまま配置を乱数で変えたコースを作れます（`fake_course.py`）。
同じ番号なら同じコースです。

| 乱数で変えるもの | 範囲 |
| --- | --- |
| スタートの向き | 0〜360° |
| チェックポイント 4 つ | 自由設計ゾーンのどこでも（互いに 9 m 以上）。マーカーの間 3.3〜3.5 m、向きはばらばら |
| ゴール・着陸機・ほかのチームのマーカー 8 本 | 自由設計ゾーンのどこでも |
| 岩 | 25〜40 個（チェックポイントを横切る通り道には置かない） |
| 小さな砂山 | 4〜7 個（高さ 0.25〜0.6 m） |
| 斜面ゾーン（左側） | 位置・幅 16〜26 m・高さ 2.0〜3.0 m・手前の斜面 19〜25°。ゆるいスロープ（9〜13°）が東か西のどちらか |
| 俯瞰撮影地点 | 半分のコースで寄る（台地の上のどこか） |
| ほかのチームのローバー | 0〜3 台 |
| 書く順番 | ばらばら（`order: auto` で並べ直す） |

```bash
./scripts/run_scenarios.sh --random 10          # 1〜10 番のコースを回して、合格率を見る
./scripts/run_scenarios.sh --random 3-7         # 3〜7 番
python3 scripts/make_sim_mission.py ~/trc2027/missions/r5 --course random:5     # 5 番を画面で見る
./scripts/sim_view.sh layout:=random course_seed:=5 slip:=0.15 mission:=$HOME/trc2027/missions/r5/mission.yaml
```

1 コース 5〜13 分ほどかかります。値を変えたら、決まったシナリオに加えて、乱数のコースの合格率が下がっていないかを見ます。

物体との接触は、地面から 18 cm 以上の部分だけで判定します（障害物検出の `height_threshold` 15 cm ＋点群の誤差・余裕）。
それより低い岩は、障害物検出も地面として扱って上を通るので、「［参考：低い物の上を通った］」とだけ出します。
**機体の最低地上高が 15 cm より低いなら、`height_threshold` を下げる必要があります**（大塚さんと確認）。

#### シミュレーターの GNSS（実物に合わせた誤差）

にせのセンサの GNSS は、大塚さんが屋外で記録した実物（ZED-F9P + CLAS、止めたまま 3 本・計約 13 分）に合わせています
（`fake_gnss.py`）。

| | 実物 | シミュレーター（既定） |
| --- | --- | --- |
| 出すトピック | Fix のとき `/gnss/clas`・`/gnss/best`（`/gnss/fix`・`/gnss` は空） | 同じ（`gnss_route:=rtk` で `/gnss/fix` に） |
| frame_id | `gps_link` | `gps_link`（`gnss_adapter` が `gnss_link` に直す） |
| 水平のずれ | 標準偏差 0.7〜1.6 cm、10〜20 秒かけてゆっくりさまよう | 1.3 cm、15 秒 |
| 上下のずれ | 1.7〜2.8 cm | 2.3 cm、13 秒 |
| 申告する誤差（共分散） | 水平 2.3〜2.8 cm・上下 4.3〜5.0 cm | 水平 2.5 cm・上下 4.6 cm |

ゆっくりさまようずれは、何回測って平均しても消えません（位置推定でならせない）。一方で、ずれの大きさ自体は
以前の想定（毎回でたらめに 2 cm）より小さく、シナリオ試験の位置誤差の平均は 2.6 cm → 1.5 cm になりました。
以前の「毎回でたらめに `sigma_gnss`（2 cm）ずれる」は `gnss_noise:=white` で使えます。

#### ほかのチームのローバー（動く障害物）

本番は、ほかのチームのローバーも同じフィールドを同時に走ります。シミュレーターでは `rovers:="ax,ay,bx,by,速さ,出発時刻; ..."`
（map 座標。a と b の間を往復する 1.0 × 0.8 × 0.6 m の箱。出発時刻はこのローバーが動き出してからの秒数）で置けます。
Foxglove の `/sim/robot` に青い箱で出ます。

```bash
./scripts/sim_view.sh layout:=open rovers:="9,-6,9,6,0.4,5" waypoints:=18,0          # 横切る
./scripts/sim_view.sh layout:=open rovers:="15,0,2,0,0.3,0" waypoints:=18,0          # 正面から来る
```

入れてある対策：

| すること | 中身 | どこで |
| --- | --- | --- |
| 動いている物を見分ける | 障害物の点を odom 座標でかたまりに分けて追いかけ、1.5 秒の位置の変化から速さを求める。0.15 m/s 以上で 0.25 m 以上動いたら「動いている」。止まって 2 秒たてば止まった物に戻す。12 m より遠い物・2 m より大きい物（壁・着陸機）・点の少ないもの（舞う砂）は対象外 | `obstacle_detector`（`tracker.py`。`/perception/obstacles/moving`） |
| 地図に跡を残さない | 動いている物の点を除いた `/perception/obstacles/static` で地図を作る。そばにいる間は「穴」の見張りも数えない | `obstacle_detector`・`local_planner` |
| 先回りしてよける | DWA で、動く物の数秒先の位置（いまの位置＋速さ×時間）と 0.5 m より近づく候補を捨てる | `dwa.py`（`moving_margin`） |
| 道を譲る | 動く物のせいで進めないときは、その場で回らずに止まって待つ。10 秒待っても空かなければ、止まった物として扱って回り込む | `local_planner`（`yield_timeout`） |
| ぶつかられそうなら離れる | 止まっていても向かってくる物とぶつかりそうなら、離れる向きへ動く（後ろへ下がるのも含む） | `dwa.evade`・`local_planner` |

安全停止（前方 1.5 m）は、動く物も含めたすべての点（`/perception/obstacles/points`）で、これまでどおり働きます。

注意：シミュレーターのほかのローバーは、こちらをよけません（最悪の場合）。本当のローバーの見え方（大きさ・形・
点の数）は機体ごとに違うので、しきい値は実機の LiDAR で人や台車を動かして確かめてから見直します。

#### 砂地（鳥取砂丘）を想定した試験と対策

シミュレーターの砂地（`fake_terrain.py`）で起こせること：

| 引数 | 起きること |
| --- | --- |
| `terrain:=dunes / steep / pit` | 砂丘・登れない急な砂丘・くぼみ。車体は地面に沿って傾き、点群も傾く。稜線やふちの陰は LiDAR から見えない |
| `slip:=0.15` | タイヤの空転。登り坂ほど増え、22° でまったく進まない |
| `soft_sand:="7,0,1.5"` | 見た目では分からないやわらかい砂（map 座標 x,y,半径）。奥では前に進めず、後ろへは抜け出せる |
| `dust:=3.0` | 風で舞い上がる砂（1 スキャンあたりの塊の数）。1〜2 スキャンで消える |
| `world:=bare` | 周りに何もない砂地 |
| `ground_mode:=resample` | 地面の点をスキャンごとに選び直す（模様のない平らな砂地。地面が LiDAR オドメトリの手がかりにならない） |
| `layout:=open` | 通り道（x 1〜17 m、y ±8 m）の物を取り除く |

傾きが 30° を超えると「転倒」、くぼみに落ちると「転落」として止まり、シナリオは不合格になります。

入れてある対策：

| 困ること | 対策 | どこで |
| --- | --- | --- |
| 砂にはまって進まない | 前進の指令を出しているのに 3 秒でほとんど進まなければ、2.5 秒下がり、その場所を地図で「通らない」にして道を引き直す（6 回で次のウェイポイントへ） | `local_planner` |
| 急な坂で転倒しそう | IMU の重力の向きで傾きを求め、18° を超えたら同じように下がって避ける | `obstacle_detector`（`/perception/terrain/tilt`）・`local_planner` |
| 傾くと地面が壁に見える | 点群を重力の向きで水平に直してから地面を判定する | `obstacle_detector` |
| 舞い上がる砂で止まる | 3 回続けて同じ所（odom 座標）に見えた点だけを障害物にする | `obstacle_detector`（`persist_scans`） |
| くぼみ・崖のふちの向こうが見えない | すぐ目の前（0.8〜1.6 m）なのに何度見ても地面が見えないマスを「穴」として通らない | `local_planner`（地図の 70） |
| 何もない砂地で LiDAR オドメトリが効かない | 地面以外の点がほとんどないあいだは、速度指令 ×（1 − 覚えた空転の割合）を速さとして EKF に入れる | `obstacle_detector`（`/perception/lidar/degenerate`）・`odom_to_twist` |

Foxglove では `/navigation/planner/map` に、障害物（100）・通らない所（90）・穴（70）が色分けされて見えます。

```bash
./scripts/sim_view.sh layout:=open soft_sand:="7,0,1.5" slip:=0.15 waypoints:=14,0   # はまって抜け出す
./scripts/sim_view.sh layout:=open terrain:=steep slip:=0.15 waypoints:=16,0         # 急な砂丘を回り込む
```

シミュレーターの地面の点はふだん world に固定しているので、LiDAR オドメトリには実際より楽な条件です
（同じ点が毎スキャン見える）。模様のない砂地の厳しさは `ground_mode:=resample` で試します。

注意：しきい値（はまったと判断する 3 秒、傾き 18°、手がかりの点数 100 など）はシミュレーターで決めた仮の値です。
実機の砂地で走らせて、空転の割合・傾き・点群の様子を記録してから見直します。

個別のトラブルは `sim_test.launch.py` / `sim_view.sh` の引数でも起こせます（画面で見ながら確かめるとき）。

```bash
./scripts/sim_view.sh layout:=dead_end waypoints:=14,0
./scripts/sim_view.sh gnss_events:="10:40:float; 60:10:outage" gnss_jump:=25:5
./scripts/sim_view.sh lidar_drop:=20:3 imu_bias:=0.01
```

#### マーカーをカメラで探す（座標が配られるのは CP1 だけ）

本番では、マーカーの座標が配られるのは 1 組だけで、ほかは「おおよその領域」、ゴールは付近の画像だけです。
ミッションファイルに、ID と領域を書くと、カメラで探してから横切ります。

```yaml
route:
  - checkpoint: [11, 12]            # 対応表にある：そのまま横切る
    name: CP1
  - checkpoint: [21, 22]            # 対応表にない：おおよその領域の中を探す
    area: [35.53987, 134.23031]     # 領域の中心
    radius: 8                       # 半径 [m]
    name: CP2
  - goal: {image: goal.jpg}         # ゴールの画像に写っているマーカーの ID を読んで探す（{id: 90} でもよい）
    standoff: 1.2                   # area・radius があればそこを、なければフィールド全体を往復して探す
```

動き方（`mission_node`）:

1. 位置の分かっているステップを続けて 1 つの区間にして走る
2. 探すステップに来たら、領域の中心から渦巻きに回る（6 m 間隔。フィールドの端 2 m より内側だけ）
3. カメラの検出（`/perception/aruco/detections`）を map 座標に直してため、同じ ID が 3 回以上・ばらつき 0.5 m 以下で見えたら「位置が分かった」
   （近く 4 m 以内で見たものを優先）。2 本とも分かったら、残りの地点は回らずにすぐ横切る
4. 途中の区間で先に見つけていれば、探さずにそのまま向かう。全部回っても見つからなければ、あきらめて次へ
   （ゴールに領域があれば、その中心へ。10 m 以内なら得点）。1 つを探すのは最大 300 秒（`search_timeout`）
5. 領域のないゴールは、フィールド全体を 9 m 間隔で往復する（カメラは前しか見えず、横 5 m より離れたマーカーは
   横を通っても写らないため）。ゴールは最後なので、競技の残り時間（30 分 − 1 分）いっぱいまで、線を半分ずらしてくり返す
6. 探す地点に 90 秒着けなければ（台地の上など）、飛ばして次の地点へ（`search_point_timeout`）

| | シミュレーター | 実機 |
| --- | --- | --- |
| 検出 | `fake_sensors_node`：本当の位置から、画角 70°・0.5〜10 m・さえぎる物・読み損ね 20 % で選び、誤差を足す | `aruco_detector_node`：画像から OpenCV（DICT_7x7_1000）で見つけ、TF で base_link に直す |
| ほかのチームのマーカー | ID 101〜（見分けの練習） | 本物 |

```bash
python3 scripts/make_sim_mission.py ~/trc2027/missions/r3s --course random:3 --search    # CP1 以外は領域だけ・ゴールは ID だけ
./scripts/sim_view.sh layout:=random course_seed:=3 slip:=0.15 mission:=$HOME/trc2027/missions/r3s/mission.yaml
./scripts/run_scenarios.sh --only trc_search            # 本番想定のコースで探す
./scripts/run_scenarios.sh --random 1-5 --search        # 乱数のコースで探す
# 実機（カメラのドライバが /camera/image_raw と /camera/camera_info を出している状態で）
ros2 run trc_perception aruco_detector_node --ros-args -p marker_size:=0.15
```

Foxglove では `/navigation/mission/markers` に、見つけたマーカー（緑の柱と ID）と探す地点が出ます。

> 未確認・これから
> - マーカーの大きさ（`marker_size`）と、カメラで何 m 先まで読めるか（シミュレーターは 10 m と仮定）。実物で測る
> - ゴールの画像の中にマーカーが写っていない場合：画像の景色と、走りながら撮った画像を照らし合わせて場所を推定する必要がある（未対応）。
>   いまは、走っている間ずっとゴールの ID を探していて、見つからなければフィールド全体を往復して探す
> - カメラの取付位置・向き（TF）を `trc_description` に足す

#### 駆動系（Jetson ↔ マイコン）とシミュレーター

ハード担当と決めた分担に合わせて、Jetson 側の駆動ノード（`trc_wheel/base_driver_node`）を作りました。
ハード担当の設計資料の「MCU ブリッジ」の Jetson 側の半分にあたります（`/cmd_vel` を受けて `/wheel/odometry` を出す）。マイコンとの通信ノードも同じ `trc_wheel` に入れる予定です。
シミュレーターは、マイコンの代わりをします（`drive:=wheels`、既定。これまでどおり /cmd_vel で直接動くのは `drive:=cmd_vel`）。

```
[走行計画・追従] local_planner → /navigation/cmd_vel_nav → safety_stop → /cmd_vel_auto → cmd_selector → /cmd_vel → base_driver（MCU ブリッジ）→ /wheel/command → マイコン
                                                                               ↑ /wheel/odometry ← /wheel/state ←（各輪のエンコーダ・電流）
                                                                              ← /wheel/battery（電源電圧）
                                                                              ← /wheel/estop（緊急停止中か）
```

| トピック | 型 | 向き | 中身 |
| --- | --- | --- | --- |
| `/wheel/command` | sensor_msgs/JointState | Jetson → マイコン | name `[left, right]`、velocity [rad/s]。20 Hz で送り続ける |
| `/wheel/state` | sensor_msgs/JointState | マイコン → Jetson | name `[front_left, rear_left, front_right, rear_right]`、position [rad]・velocity [rad/s]・effort [A] |
| `/wheel/battery` | sensor_msgs/BatteryState | マイコン → Jetson | voltage [V] |
| `/wheel/estop` | std_msgs/Bool | マイコン → Jetson | 緊急停止中か（変わったときと 1 秒ごと） |
| `/wheel/odometry` | nav_msgs/Odometry | Jetson | 車輪の回転から求めた速さと、それを足し合わせた位置・姿勢（位置推定は速さだけ使う） |
| `/localization/wheel/slip` | std_msgs/Float64 | Jetson | 空転の割合（1 − LiDAR オドメトリの速さ / 車輪の速さ） |

- **左右の車輪の速さ**：`vl = v − w·B·k/2`、`vr = v + w·B·k/2`（B：左右の間隔、k：回りにくさ）。寸法は `trc_wheel/config/drive.yaml`（決まったら合わせる）。
  k は実機で、その場で 1 回転する指令を出して実際に回った角度から求める
- **止める仕組み**：駆動指令の選択は、選んだ指令が 0.5 秒来なければゼロ速度を出す。base_driver も /cmd_vel が 0.5 秒来なければ 0 を送る。マイコン（シミュレーターの代わり）は 0.3 秒指令が来なければ止める（Jetson が固まったとき）
- **緊急停止**：マイコンが目標を 0 にし、`/wheel/estop` を返す。Jetson は動き続け、経路計画（`local_planner`）は止まって待ち、
  はまった判定・抜け道探しをしない。ミッション（`mission_node`）は探す時間を数えない（競技の残り時間は数える）
- **車輪オドメトリ**：`odom_to_twist` が、LiDAR オドメトリが使えない間（何もない台地の上など）に出す速さを、
  これまでの「速度指令 ×（1 − 空転 36 %）」から「車輪の速さ ×（1 − 測った空転率）」に変えた。
  LiDAR オドメトリが使える間は、車輪の速さとの比で空転率を覚える（`/localization/wheel/slip`）。
  車輪の速さは空転すると多めに出るので、EKF には直接は入れていない
- **実機でやること**：マイコン（RoboClaw）との通信ノード（`/wheel/command` を受けて `/wheel/state` などを返す）。通信方式が決まってから

試験：`estop`（20 秒後に 15 秒の緊急停止。止まっている間に動かないか・解除後に最後まで行くか）、
`driver_freeze`（25 秒後に Jetson の駆動ノードが固まる。マイコン側で止まり続けるか）。

```bash
ros2 launch trc_bringup sim_test.launch.py estop:="20:15"        # 緊急停止を試す
ros2 launch trc_bringup sim_test.launch.py driver_freeze:=25.0   # Jetson が固まったつもり
ros2 topic echo /wheel/state                                     # 各輪のエンコーダ・回転の速さ・電流
```

#### 駆動指令の選択と手動操作（テレオペ）

ハード担当の設計資料（「テレオペと駆動指令」）に合わせた構成です。`/cmd_vel` を出すのは駆動指令の選択（`cmd_selector_node`）だけです。

```
ゲームパッド /joy ─▶ teleop_twist_joy ─▶ /cmd_vel_teleop ─┐
             └────▶ drive_mode（走行モード管理）─▶ /drive/mode（AUTO / TELEOP / STOP）─┤
安全停止 ─▶ /cmd_vel_auto ─────────────────────────────────────────────────────────────┼▶ cmd_selector ─▶ /cmd_vel
```

```bash
ros2 launch trc_drive command.launch.py                                   # 実機：STOP で始める
ros2 topic pub --once /drive/mode_request std_msgs/msg/String "{data: auto}"  # ほかのターミナルから切り替える
ros2 topic echo /drive/mode
```

| 決まり | 中身 |
| --- | --- |
| モードの切り替え | ゲームパッドのボタンを押した瞬間（STOP のボタンが優先）、または `/drive/mode_request`（auto / teleop / stop） |
| 手動操作 | イネーブルボタン（LB）を押している間だけ動く。スティックの番号・最高速度は `trc_drive/config/teleop.yaml` |
| ゲームパッドの途絶 | TELEOP 中に `/joy` が 0.5 秒来なければ STOP。戻すときはボタンを押し直す（勝手に走り出さない） |
| 選んだ指令が来ない | 0.5 秒来なければゼロ速度（STOP のときも 10 Hz でゼロ速度を出し続ける） |
| シミュレーター | `sim_test` は `initial_mode:=auto`、ゲームパッドなしで起動する |

> ゲームパッドの機種は未定なので、ボタン・軸の番号は仮の値（Xbox 系）。`ros2 topic echo /joy` で確かめて合わせる。
> 受信機によっては、無線が切れても最後の入力を出し続けるので、実機で途絶の判定を確かめる。

#### 地上局へ送る状態（テレメトリ）

`telemetry_node`（`trc_telemetry`、`localization.launch.py` が起動）が、推定位置・向き・走行モード・GNSS の診断・ミッションの状態・電源電圧・緊急停止を
`/telemetry/state`（`trc_msgs/RoverState`、1 Hz）にまとめます。LoRa（STM32 経由）と Wi-Fi の送信ノードはこれを購読します（どちらも未作成）。

```bash
ros2 topic echo /telemetry/state
```

#### 車体の動き（シミュレーター）

これまでは速度指令がそのまま車体の動きになっていました。実機（約 30 kg・スキッドステア）に近づけるため、
`fake_vehicle.py` で次を入れています（`vehicle:=skid`、既定。これまでどおりは `vehicle:=ideal`）。

| | 値 | 引数 |
| --- | --- | --- |
| モータの応答の遅れ | 時定数 0.25 s | `motor_tau` |
| 加速度の上限 | 0.6 m/s² | `max_accel` |
| 車輪の最高速度 | 0.7 m/s（曲がりながら速いと頭打ち） | `max_wheel_speed` |
| 回りにくさ | 車輪の速度差の 1/1.4 しか回らない（横滑りが要るため） | `turn_ratio` |
| 指令の遅れ | 0.06 s | - |

4 輪か 2 輪か・モータが決まったら、実機で測った値に合わせます。

#### 坂の上での向きのずれ（IMU の傾きの打ち消し）

EKF は平面で考えていて、IMU のジャイロの z を、そのまま向きの変わる速さとして使っていました。
坂の上で車体が傾いたままその場で回ると、ジャイロの z は cos(傾き) 倍しか出ないので、18° のスロープの上で 1 回転すると約 18° ずれます
（乱数のコースで、台地のスロープの上で何度も回ったときに、向きの誤差が 20〜45° に跳ねていた原因）。

`imu_level_node` が、加速度計で求めた真上の向きへの回転の速さを `/localization/imu/level` に出し、EKF と `odom_to_twist` はこれを使います。
あわせて `odom_to_twist` は、IMU の回転の速さと合わない（0.12 rad/s 以上）・スキッドステアではありえない横向きの速さ（0.2 m/s 以上）の
LiDAR オドメトリを、跳んだものとして捨てます（何もない台地の上での小さな合わせ間違いが、向きのずれになるのを防ぐ）。

シナリオ試験は、向きの誤差の時系列を `yaw_<シナリオ>.csv`（時刻・本当の位置・本当の向き・誤差）に保存します。

## 4. 実機のセンサを動かす

### GNSS（大塚さんの gnss_fix）

GNSS のドライバは [gnss_fix](https://github.com/tikutikuwa/gnss_fix) を使います。KISS-ICP と同じ `~/trc2027/deps_ws` に置きます。

```bash
cd ~/trc2027/deps_ws/src && git clone https://github.com/tikutikuwa/gnss_fix.git
cd ~/trc2027/deps_ws && rosdep install --from-paths src/gnss_fix --ignore-src -r -y
colcon build --symlink-install --packages-select gnss_fix --cmake-args -DCMAKE_BUILD_TYPE=Release
```

受信機の事前設定（測位周期・CLAS の補正の経路）は gnss_fix の README を参照。

```bash
ros2 launch trc_bringup sensors.launch.py                          # ポートは gnss_fix の既定（/dev/serial/by-id/ の u-blox）
ros2 launch trc_bringup sensors.launch.py gnss_port:=/dev/ttyACM0  # ポートを指定するとき
ros2 topic echo /gnss/best --once                                   # gnss_fix の出力（有効な測位）
```

gnss_fix は測位の状態でトピックを分けても出します（`/gnss` = RTK Fix 以外、`/gnss/fix` = RTK Fix、`/gnss/clas` = CLAS で RTK Fix）が、
ハード担当の設計資料の方針どおり、位置推定は **`/gnss/best`（有効な測位すべて）と `/diagnostics`（受信機の診断）だけ**を読みます。
`gnss_adapter_node`（localization.launch.py が起動）を通して使います。

| gnss_adapter_node がすること | 理由 |
| --- | --- |
| 精度（共分散）が不明・0 のときは、RTK Fix 5 cm / Float 50 cm / DGPS 1.5 m / 単独 3 m とみなす | 0 のまま EKF に入れると「完全に正確」と扱われる。向きの初期化が単独測位を RTK と取り違える |
| 精度が 1 cm より小さければ 1 cm にする | 受信機が楽観的すぎるときの保険 |
| `frame_id` を `gnss_link` にそろえる | URDF のアンテナの取付位置を使うため（gnss_fix の既定は `gps_link`） |
| `/gnss/best` の status と診断の `fix_mode` から `/localization/gnss/quality` を作る（4 RTK Fix / 5 Float / 2 DGPS / 1 単独 / 0 未測位）。RTK は Fix も Float も status が同じなので、`fix_mode`（`rtk_fixed`・`clas_fixed`）で分ける。診断が 3 秒来なければ控えめに Float | 経路計画（RTK Fix のときだけ速く走る）、制御履歴（CSV）の `gnss_quality` 列、地上局 |

```bash
ros2 launch trc_bringup localization.launch.py   # 別のターミナルで
ros2 topic echo /localization/gnss/quality                     # 4 = RTK Fix、5 = RTK Float、1 = 単独測位
```

### LiDAR（ドライバと LiDAR オドメトリ）

外部のパッケージは、別のワークスペース `~/trc2027/deps_ws` にまとめます（自分たちのコードと混ぜないため）。

```bash
mkdir -p ~/trc2027/deps_ws/src && cd ~/trc2027/deps_ws/src
git clone https://github.com/unitreerobotics/unilidar_sdk2.git   # L2 のドライバ（ROS 2 用のフォルダがある）
git clone https://github.com/PRBonn/kiss-icp.git                 # LiDAR オドメトリ
cd ~/trc2027/deps_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
```

- unilidar_sdk2 の ROS 2 パッケージの場所や設定方法は、リポジトリの README を確認してください（点群は `/unilidar/cloud`、IMU は `/unilidar/imu` が初期値）。
- **L2 は USB（シリアル）でつなぐ**：Jetson の Ethernet ポートは通信系統で使う可能性があるので空けておく。
  L2 は工場出荷時は Ethernet（UDP）モードなので、一度だけシリアルモードに切り替える（work mode を 8 にする。切り替えには一度 Ethernet でつなぐか、Windows の Unilidar 2 で付属の転送モジュール経由で設定する）。
  切り替えたら、ドライバの設定でシリアルを選び、ポート（`ls /dev/ttyUSB* /dev/ttyACM*` で確認）を指定する。
- KISS-ICP は apt では入らないので、ソースからビルドします（依存ライブラリはビルド中に自動でダウンロードされる。初回は数分かかる）。
- 毎回使うなら `~/.bashrc` に追加しておきます：`echo 'source ~/trc2027/deps_ws/install/setup.bash' >> ~/.bashrc`（trc2027-rover の行より**前**に書く）

KISS-ICP は、位置推定に合う設定（`trc_localization/config/kiss_icp.yaml`）で起動します。

```bash
ros2 launch trc_localization lidar_odometry.launch.py    # 出力は /localization/kiss/odometry
```

この launch ファイルで、次の設定を済ませています（KISS-ICP をそのまま起動すると合わないので注意）。

- 出力の座標系を `odom`、ロボット側を `base_link` にする（`base_link` からの取付位置は `trc_description` の TF を使う）
- **TF（odom→base_link）は配信しない**（EKF が配信するので、二重になるとおかしくなる）
- `use_sim_time` は既定で `false`（KISS-ICP 自体の launch ファイルは既定が `true` なので、実機では使わない）
- 点ごとの時刻による歪み補正（deskew）は切ってある。L2 の点群に時刻が入っているか確認してから試す

### 位置推定

```bash
ros2 launch trc_localization lidar_odometry.launch.py                        # ターミナル1
ros2 launch trc_bringup localization.launch.py lidar_odom_topic:=/localization/kiss/odometry  # ターミナル2
ros2 topic echo /localization/odometry/global   # map 座標の位置と向き
```

スタート直後に RTK Fix の状態で 3 m 以上走ると、向きが決まり、GNSS が地図に入り始めます。

## 5. 制御履歴を記録する（大会提出用）

大会規定では、時刻・位置・方位・制御指令を 1 Hz 以上で記録し、提出・説明する必要があります。
位置推定と一緒に起動すると、`~/trc2027/logs/control_history_日時.csv` に記録されます。

```bash
ros2 launch trc_bringup localization.launch.py log_history:=true                 # 2 Hz（既定）
ros2 launch trc_bringup localization.launch.py log_history:=true history_rate:=5 # 5 Hz
```

| 列 | 内容 |
| --- | --- |
| `time` | 記録した時刻（タイムゾーン付き） |
| `latitude` / `longitude` | 推定位置（`/localization/gps/filtered`） |
| `map_x` / `map_y` | map 座標の位置 [m] |
| `heading_deg` | 方位（北が 0 度、時計回り）。向きが決まる前は空欄 |
| `speed_mps` | 速さ |
| `gnss_quality` | RTK の状態（4 = Fix） |
| `cmd_linear` / `cmd_angular` | 制御指令（`/cmd_vel`、駆動指令の選択が選んだ最終の指令） |
| `cmd_age_sec` | 最後に制御指令を受け取ってからの時間 |
| `control_mode` | 走行モード（`/drive/mode`：auto / teleop / stop） |

- 1行ごとにファイルに書き出すので、途中で電源が落ちても、それまでの記録は残ります。
- データが来ていない項目は空欄になります（センサが止まっていた時間が後から分かる）。

## 6. 走行データを記録して、あとで再生する

```bash
# 記録（計測治具を押して歩くときなど）。~/trc2027/bags/sand_01 に保存
ros2 launch trc_bringup record.launch.py name:=sand_01
```

再生して位置推定を試す（何度でもやり直せる）：

```bash
ros2 launch trc_bringup localization.launch.py use_sim_time:=true
ros2 bag play ~/trc2027/bags/sand_01 --clock
```

LiDAR オドメトリも `use_sim_time:=true` で起動してください。

## これからやること（TODO）

- [ ] `trc_description` の取付位置を実測して書き換える
- [ ] 実データで gnss_fix の共分散（受信機の NAV-COV）が実際の誤差と合っているか確かめる
- [ ] 坂（登坂ゾーン）を走るなら `two_d_mode` を見直す
- [ ] Jetson で EKF が `Failed to meet update rate` を出す場合は、`ekf.yaml` の `frequency` を 20 などに下げる
- [ ] 点群から障害物・路面を推定するノード
