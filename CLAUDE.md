# CLAUDE.md — trc2027-rover

鳥取ローバーチャレンジ 2027（エントリー部門、大会 2027/3/19〜21、エントリー締切・設計計画書 2027/1/8）のローバーのソフト。
2 人チーム：島野（ソフト）、大塚さん（ハード・物品）。ROS 2 Jazzy（Ubuntu 24.04）、Python。

## 守ること

- 返事は日本語で。専門用語は短く言い換える（ROS 初心者向け）
- `rover/trc_*`（機能ごとの別リポジトリ）・`scripts/`・設定ファイルの変更はブランチを切って PR にする（`rover/trc_*` はその機能のリポジトリに PR）。文書（docs・CLAUDE.md）や `.gitignore` の小さな直しは main に直接コミットしてよい。**PR のマージは「マージして」と言われたときだけ**
- Jetson の Ethernet は通信用に空けておく（LiDAR などは USB）
- コミット・ログ・コメントは日本語

## 構成（rover/）

機能（パッケージ）は**それぞれ別のリポジトリ**（`github.com/Richiesss/<パッケージ名>`、公開）。このリポジトリは docs・scripts・`rover.repos`・機能をまたぐ試験 `tests/` を持つまとめ役で、`rover/trc_*` は git で無視している。

| パッケージ | 中身 |
| --- | --- |
| trc_localization | 位置推定：EKF 2 段（odom・map）＋ navsat、KISS-ICP、`odom_to_twist`（LiDAR の跳び・IMU との食い違いを捨てる、空転率）、`imu_level_node`（坂の上でのジャイロの傾き打ち消し）、`heading_init`、`gnss_adapter`、`localization_pose_node` |
| trc_sim | シミュレーター `fake_sensors_node`（`fake_world/terrain/course/gnss/rovers/vehicle/camera.py`）、表示・試験用（`path_publisher`・`position_error`・`scripted_driver`） |
| trc_perception | 周辺認識：障害物検出（`obstacle_detector`、動く物の追跡 `tracker.py`）、ArUco（`aruco_math.py`、実機用 `aruco_detector_node`） |
| trc_navigation | 走行計画・追従：`local_planner`（DWA＋グリッド A*＋高さの地図 20 m）→ `/navigation/cmd_vel_nav` → 安全停止 `safety_stop` → `/cmd_vel_auto`、`mission_node`（緯度経度 → ウェイポイント、順番の自動決定、マーカーをカメラで探す）、`marker_map.py` |
| trc_drive | 走行モード管理 `drive_mode_node`（`/joy`・`/drive/mode_request` → `/drive/mode`）、駆動指令の選択 `cmd_selector_node`（`/cmd_vel_auto`・`/cmd_vel_teleop` → `/cmd_vel`、送り手はここだけ）。ゲームパッドは `config/teleop.yaml` |
| trc_wheel | 設計資料の「MCU ブリッジ」の Jetson 側 `base_driver_node`：/cmd_vel → `/wheel/command`（左右 rad/s、0.5 s で 0）、`/wheel/state` → `/wheel/odometry`（位置・姿勢・速度）。寸法は `config/drive.yaml`。マイコンとの通信ノードは未作成 |
| trc_telemetry | 車体状態の集約 `telemetry_node` → `/telemetry/state` |
| （GNSS） | ドライバはハード担当の gnss_fix（`~/trc2027/deps_ws`）、受信機の設定スクリプトは `sandbox/gnss/`。前の `trc_gnss` はやめた（アーカイブ） |
| trc_msgs | 独自メッセージ `DriveMode`（AUTO/TELEOP/STOP）・`RoverState`（`/telemetry/state`） |
| trc_logging / trc_description / trc_bringup | 制御履歴の記録 `control_history_node`、URDF、組み合わせの起動ファイル（`sim_test`・`navigation`・`localization`・`sensors`）。各機能の launch は各パッケージの `launch/`（`trc_drive` の `command`、`trc_wheel` の `wheel`、`trc_navigation` の `navigation`・`safety`、`trc_perception` の `perception` など） |

詳しい説明は `docs/setup-native.md`（トピックの表・シナリオの一覧・各機能の説明）。I/F（トピック名・型）は `docs/interface.md`。
**トピック名の頭は、出す機能のリポジトリ名**（例 `/perception/obstacles/static`。例外は設計資料で決まった `/cmd_vel` 系・ドライバ・ROS 標準の名前）。
**機能（パッケージ）どうしはトピックだけでつなぐ**：ほかの機能のファイルを import しない（`trc_msgs` だけ可、テストは `trc_sim` も可）、機能の launch は自分のノードだけ、共有トピックは I/F 表に書く。`tests/test_module_boundaries.py` が確かめる。
トピック名・型と、どの機能（リポジトリ）が出すかは、ハード担当の設計資料（`docs/TRC2027_Doc/system-blocks/ros2-topics.md`、別リポジトリ）に合わせる：`/cmd_vel` は TwistStamped、速度指令は走行計画・追従（`/navigation/cmd_vel_nav` → 安全停止）→ `/cmd_vel_auto` → 駆動指令の選択 → `/cmd_vel` → MCU ブリッジ → `/wheel/odometry`、`/telemetry/state` は車体状態の集約、GNSS は `/gnss/best`＋`/diagnostics`、カメラは `/camera/image_raw`。

## よく使うコマンド

```bash
vcs import rover < rover.repos                               # 機能のリポジトリを取ってくる（初回。以後は vcs pull rover）
vcs status rover                                             # どの機能のリポジトリに変更があるか
colcon build --symlink-install --base-paths rover && source install/setup.bash
python3 -m pytest -q rover tests                             # 単体テスト＋境目の試験
./scripts/run_scenarios.sh                                   # 全シナリオ（2〜3 時間）
./scripts/run_scenarios.sh --only estop,driver_freeze        # 一部だけ
./scripts/run_scenarios.sh --random 1-5                      # 乱数のコース（--random 3 は 1〜3 になる。1 本だけは 3-3）
./scripts/run_scenarios.sh --random 1-4 --search             # CP1 以外はカメラで探す（本番想定）
python3 scripts/make_sim_mission.py ~/trc2027/missions/r3s --course random:3 --search
./scripts/sim_view.sh layout:=random course_seed:=3 slip:=0.15 mission:=$HOME/trc2027/missions/r3s/mission.yaml
./scripts/foxglove_tunnel.sh                                 # Mac 側。ws://localhost:8765（VS Code の Remote-SSH なら自動転送されるので不要）
cat ~/trc2027/logs/nightly/latest.md                         # 夜間の回帰試験の結果（自動化は docs/automation.md）
```

結果は `~/trc2027/logs/scenarios_<日時>/`（`results.md`、`scenario_*.log`、`truth_*.csv`、向き誤差の時系列 `yaw_*.csv`）。

## 開発マシン trc-dev の注意

- リポジトリは `~/trc2027/trc2027-rover`。大塚さんの foxglove_bridge（ポート 8876）と混ざらないよう **`export ROS_DOMAIN_ID=28`**
- ノードが固まるときは古い共有メモリ：`rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*`
- `pkill -f` は自分のシェルに当たることがあるので PID で止める。長い試験は `setsid` で裏に回す
- ROS ノードを足したら `colcon build` が要る（symlink install でも入口のスクリプトは作り直し）

## いまの状態（2026-12-01）

- main に PR #12〜#18 をマージ済み。直近：
  - #16 乱数のコース・高さの地図 20 m
  - #17 坂の上での向きのずれ対策・マーカーのカメラ探索・車体モデル
  - #18 駆動 I/F・緊急停止
- サンドボックスの回帰試験：決まったシナリオ 37/37、乱数のコース 1〜5、探索ありの 2〜4 は合格
- ハード（大塚さん）：4 輪スキッドステア、goBILDA Saturn 5303 ×4（試作は Pololu 37D ×2）、RoboClaw（またはマイコン）、24 V LiFePO4、LoRa（ES920LR3）本線＋Wi-Fi。
  緊急停止はマイコンが目標を 0 にする（Jetson は動き続ける）。車輪径 250〜300 mm、間隔・地上高は未定

## 次の候補

1. 設計計画書（1/8 締切）のソフト側の下書き
2. I/F 表の叩き台（トピック名・型・単位・座標系・周期・送り手と受け手）を大塚さんに出す
3. LoRa：地上局からの開始・停止・緊急停止、1 秒ごとの状態（少ない通信量で）。ミッションを「開始コマンドで走り出す」に
4. ルール必須の制御履歴（時刻・位置・方位・指令、1 Hz 以上）の記録の確認
5. マイコンとの通信ノード（通信方式が決まってから）、寸法・減速比・turn_ratio を実機に合わせる
6. ゴールの画像から場所を推定（画像にマーカーが写っていない場合）

## 分かっている課題

- 領域のないゴールの探索は時間がかかる（最大 10 分以上）
- マーカーの大きさ・カメラで読める距離は未測定（シミュレーターは 10 m と仮定）
- 何もない台地の上では LiDAR オドメトリが跳ぶ（車輪の速さ×空転率で補う）
- 実機 PC の時計がずれている（大塚さん側で時刻合わせ）
