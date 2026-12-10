# 開発の自動化

| 仕組み | いつ動く | 何をする | 設定 |
| --- | --- | --- | --- |
| GitHub Actions | PR を出したとき・main に入ったとき | ROS 2 Jazzy のコンテナで `rover.repos` の全機能をそろえてビルドと単体テスト（機能のリポジトリの PR では、その機能だけ PR の版）。結果は PR の下に ✓／✗ で出る | `.github/workflows/test.yml`（機能のリポジトリからも呼ぶ） |
| 夜間の回帰試験 | 毎晩 0:30（trc-dev の cron） | main の最新で、決まったシナリオ全部＋乱数のコース 1〜5＋探索ありの 2〜4（4 時間ほど）。前の晩と比べて悪くなったものを先頭にまとめる | `scripts/nightly.sh` |
| Claude Code の hook | Claude が `rover/` の `.py` を書き換えたとき | そのパッケージの単体テストを回し、失敗したら Claude に伝える | `.claude/settings.json` |
| Claude Code の hook | Claude Code を開いたとき | 夜間の回帰試験の結果の要約を Claude に渡す（悪くなったものから直せる） | `.claude/settings.json` |
| VS Code | Remote-SSH で trc-dev を開いたとき | foxglove_bridge（8765）を Mac に自動転送。よく使うコマンドをタスクに登録 | `.vscode/` |

## GitHub Actions

GitHub のサーバーで動くので、trc-dev には何も入れない。シナリオ試験（シミュレーター）は重いのでここでは回さない。
落ちたら PR の「Checks」タブでログを見る。

## 夜間の回帰試験

```bash
./scripts/install_nightly.sh              # 毎晩 0:30 に回すよう cron に登録（--remove で外す）
cat ~/trc2027/logs/nightly/latest.md      # いちばん新しい結果
NIGHTLY_ARGS="--only baseline" ./scripts/nightly.sh   # 1 本だけで試す（2 分ほど）
```

- 作業中のフォルダは触らない。main の最新を `~/trc2027/nightly`（git worktree：同じリポジトリの別の取り出し先）に取り出し、各機能のリポジトリの main を `vcs import` で取り直してビルドする。試験した版は `versions.repos`（`vcs import rover < versions.repos` で再現できる）
- `ROS_DOMAIN_ID=28`・同じ機体の中だけで通信する（ほかの人のノードと混ざらない）
- 自分のシミュレーター（`sim_view` など）が動いていたら、その晩は回さない（シナリオ試験は自分のノードを止めてから始めるため）
- 結果：`~/trc2027/logs/nightly/<日時>/summary.md`（要約と表）、`build.log`・`pytest.log`・`run.log`、シナリオごとのログ
- 「悪くなった」は、前の晩に合格したシナリオが不合格になったもの。乱数のコースは時間の揺らぎで落ちることもあるので、
  ログを見て、続けて落ちるかで判断する

## Claude Code の hook

`.claude/settings.json` に書いてあり、リポジトリを開いた人全員に効く。`/hooks` で中身の確認・一時的な停止ができる。
単体テストの hook は、書き換えたパッケージの `test/` だけを回す（数秒）。

## VS Code

- **Foxglove**：Remote-SSH で trc-dev を開いていれば、`sim_view` を起動すると 8765 番が Mac に自動で転送される
  （「ポート」タブに出る）。Mac の Foxglove で `ws://localhost:8765` につなぐ。`scripts/foxglove_tunnel.sh` は要らない
- **VS Code の中で見たいとき**：コマンドパレット →「Simple Browser: Show」で Foxglove の Web 版を開ける可能性がある（未確認。
  ログインや埋め込みの制限で開けない場合は、ブラウザか Foxglove のデスクトップ版を使う）
- **タスク**：コマンドパレット →「Tasks: Run Task」で、ビルド・単体テスト・シナリオ試験・sim_view・夜間試験の結果を選べる
- ターミナルとタスクには `ROS_DOMAIN_ID=28` が自動で入る
