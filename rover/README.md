# rover/ — 本番のコード（ROS 2 Jazzy パッケージ）

各機能（パッケージ）は**それぞれ別のリポジトリ**です。このフォルダには、vcstool で取ってきたものが入ります（git では無視）。

```bash
cd ~/trc2027/trc2027-rover
vcs import rover < rover.repos   # 初回：rover/trc_* に clone
vcs pull rover                   # 2 回目から：まとめて最新に
vcs status rover                 # どのリポジトリに変更があるか
```

| パッケージ | リポジトリ | 役割 |
| --- | --- | --- |
| `trc_localization` | [Richiesss/trc_localization](https://github.com/Richiesss/trc_localization) | 位置推定（EKF 2 段＋navsat、KISS-ICP、向きの初期化、`gnss_adapter`） |
| `trc_perception` | [Richiesss/trc_perception](https://github.com/Richiesss/trc_perception) | 周辺認識：障害物検出・ArUco マーカー検出 |
| `trc_navigation` | [Richiesss/trc_navigation](https://github.com/Richiesss/trc_navigation) | 走行計画・追従：経路計画（DWA＋A*）・安全停止・ミッション（`/cmd_vel_auto` を出す） |
| `trc_drive` | [Richiesss/trc_drive](https://github.com/Richiesss/trc_drive) | 走行モード管理・テレオペ・駆動指令の選択（`/cmd_vel`） |
| `trc_mcu_bridge` | [Richiesss/trc_mcu_bridge](https://github.com/Richiesss/trc_mcu_bridge) | MCU ブリッジの Jetson 側：`/cmd_vel` ⇄ 左右の車輪、`/wheel/odometry` |
| `trc_logging` | [Richiesss/trc_logging](https://github.com/Richiesss/trc_logging) | 制御履歴の記録 |
| `trc_telemetry` | [Richiesss/trc_telemetry](https://github.com/Richiesss/trc_telemetry) | 車体状態の集約（`/telemetry/state`） |
| `trc_sim` | [Richiesss/trc_sim](https://github.com/Richiesss/trc_sim) | シミュレーター（実機と同じトピック） |
| `trc_description` | [Richiesss/trc_description](https://github.com/Richiesss/trc_description) | URDF（センサーの取付位置。値は仮） |
| `trc_msgs` | [Richiesss/trc_msgs](https://github.com/Richiesss/trc_msgs) | 独自メッセージ（`DriveMode`・`RoverState`） |
| `trc_bringup` | [Richiesss/trc_bringup](https://github.com/Richiesss/trc_bringup) | 各機能の launch を組み合わせる起動ファイル |

- 機能どうしはトピックだけでつなぐ（決まりは `docs/interface.md` の 2 章、`tests/test_module_boundaries.py` が確かめる）
- GNSS のドライバはハード担当の gnss_fix（別ワークスペース）、受信機の設定スクリプトは `sandbox/gnss/`。前の `trc_gnss` はやめた（アーカイブ）
- 機能を足すときは、GitHub にリポジトリを作って `rover.repos` に 1 項目足す
- `sandbox/` で動作を確認できたものだけを、整理してここ（機能のリポジトリ）に移します
