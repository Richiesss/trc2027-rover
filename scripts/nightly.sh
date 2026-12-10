#!/usr/bin/env bash
# 夜間の回帰試験（trc-dev の cron から起動する。手で起動してもよい）。
#
# origin/main の最新と、各機能のリポジトリ（rover.repos）の main の最新を、作業中のフォルダとは別の場所
# （git worktree：~/trc2027/nightly）に取り出してビルドし、
# 決まったシナリオ全部＋乱数のコース 1〜5＋探索ありの 2〜4 を回して、前の晩の結果と比べる。
#
#   ./scripts/nightly.sh                 # 全部（4 時間ほど）
#   NIGHTLY_ARGS="--only baseline" ./scripts/nightly.sh   # 試しに 1 本だけ（乱数・探索は回さない）
#
# 結果：~/trc2027/logs/nightly/<日付>/（シナリオごとのログ）、summary.md（前の晩との比較）、
#       ~/trc2027/logs/nightly/latest.md（いちばん新しい summary.md への近道）
# 入れ方・外し方：scripts/install_nightly.sh


REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WORK="${NIGHTLY_WORKTREE:-$HOME/trc2027/nightly}"
OUT="${NIGHTLY_OUT:-$HOME/trc2027/logs/nightly}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
DEPS_DIR="${DEPS_DIR:-$HOME/trc2027/deps_ws}"

# 開発機 trc-dev の決まり：ほかの人の foxglove_bridge と混ざらない番号、同じ機体の中だけで通信する
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-28}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

mkdir -p "$OUT"
log() { echo "[$(date '+%F %T')] $*"; }

# 2 つ同時に走らせない
exec 9>"$OUT/.lock"
if ! flock -n 9; then
  log "前の夜間試験がまだ動いているので、今回は回しません"
  exit 0
fi

# 自分のシミュレーター（sim_view など）が動いていたら回さない（シナリオ試験は自分のノードを止めてから始めるため）
PATTERN='ekf_node|navsat_transform_node|kiss_icp_node|foxglove_bridge|trc_(localization|logging|telemetry|perception|navigation|drive|mcu_bridge|sim)/lib|ros2 launch trc_bringup'
if pgrep -u "$(id -u)" -f "$PATTERN" >/dev/null; then
  log "自分の ROS のノードが動いているので、今回は回しません:"
  pgrep -a -u "$(id -u)" -f "$PATTERN" | head -5
  exit 0
fi

# origin/main の最新を取り出す
git -C "$REPO_DIR" fetch -q origin main || { log "git fetch に失敗"; exit 1; }
if [ ! -e "$WORK/.git" ]; then
  git -C "$REPO_DIR" worktree add -q --detach "$WORK" origin/main || { log "worktree を作れません"; exit 1; }
fi
git -C "$WORK" checkout -q --detach origin/main || { log "checkout に失敗"; exit 1; }
COMMIT="$(git -C "$WORK" log -1 --format='%h %s')"
DAY_DIR="$OUT/$(date +%Y%m%d_%H%M)"
mkdir -p "$DAY_DIR"
echo "$COMMIT" > "$DAY_DIR/commit.txt"

# 機能（パッケージ）ごとのリポジトリの main の最新を rover/ にそろえる（毎晩取り直す）
if [ -f "$WORK/rover.repos" ]; then
  if ! (cd "$WORK" && vcs import --force rover < rover.repos > "$DAY_DIR/vcs.log" 2>&1); then
    log "機能のリポジトリを取ってこられません（$DAY_DIR/vcs.log）"; exit 1
  fi
  # どの版を試験したか（vcs import rover < versions.repos で同じ版を再現できる）
  (cd "$WORK" && vcs export --exact rover > "$DAY_DIR/versions.repos" 2>/dev/null)
fi
log "main $COMMIT を試験します → $DAY_DIR"

# ビルド
# shellcheck disable=SC1090
source "$ROS_SETUP"
# shellcheck disable=SC1091
source "$DEPS_DIR/install/setup.bash"
if ! (cd "$WORK" && colcon build --symlink-install --base-paths rover > "$DAY_DIR/build.log" 2>&1); then
  log "ビルドに失敗（$DAY_DIR/build.log）"
  echo "build_failed" > "$DAY_DIR/status.txt"
  python3 "$REPO_DIR/scripts/nightly_compare.py" "$OUT" "$DAY_DIR"
  exit 1
fi

# 単体テスト
# shellcheck disable=SC1091
if ! (cd "$WORK" && source install/setup.bash && python3 -m pytest -q rover $([ -d tests ] && echo tests) > "$DAY_DIR/pytest.log" 2>&1); then
  log "単体テストに失敗（$DAY_DIR/pytest.log）。シナリオ試験は続けます"
  echo "pytest_failed" > "$DAY_DIR/status.txt"
fi

# シナリオ試験
run() { "$WORK/scripts/run_scenarios.sh" --log-dir "$DAY_DIR" "$@" >> "$DAY_DIR/run.log" 2>&1; }
if [ -n "${NIGHTLY_ARGS:-}" ]; then
  # shellcheck disable=SC2086
  run $NIGHTLY_ARGS
else
  ALL="$("$WORK/scripts/run_scenarios.sh" --list | awk '{print $1}' | paste -sd, -)"
  run --only "$ALL" --random 1-5
  run --random 2-4 --search
fi

python3 "$REPO_DIR/scripts/nightly_compare.py" "$OUT" "$DAY_DIR"
log "終わりました: $DAY_DIR/summary.md"
